// Copyright 2010-2020 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <stdio.h>
#include <string.h>
#include <stdalign.h>
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ll_cam.h"
#include "cam_hal.h"

#if (ESP_IDF_VERSION_MAJOR == 3) && (ESP_IDF_VERSION_MINOR == 3)
#include "rom/ets_sys.h"
#else
#include "esp_timer.h"
#include "esp_cache.h"
#include "hal/cache_hal.h"
#include "hal/cache_ll.h"
#include "esp_idf_version.h"
#ifndef ESP_CACHE_MSYNC_FLAG_DIR_M2C
#define ESP_CACHE_MSYNC_FLAG_DIR_M2C 0
#endif
#if CONFIG_IDF_TARGET_ESP32
#include "esp32/rom/ets_sys.h"  // will be removed in idf v5.0
#elif CONFIG_IDF_TARGET_ESP32S2
#include "esp32s2/rom/ets_sys.h"
#elif CONFIG_IDF_TARGET_ESP32S3
#include "esp32s3/rom/ets_sys.h"
#elif CONFIG_IDF_TARGET_ESP32S31
#include "esp32s31/rom/ets_sys.h"
#endif
#endif // ESP_IDF_VERSION_MAJOR

#if CONFIG_LOG_DEFAULT_LEVEL_NONE
#define ESP_CAMERA_ETS_PRINTF(f, ...)
#else
#define ESP_CAMERA_ETS_PRINTF(f, ...) ets_printf(f, ##__VA_ARGS__)
#endif

#if CONFIG_CAMERA_TASK_STACK_SIZE
#define CAM_TASK_STACK             CONFIG_CAMERA_TASK_STACK_SIZE
#else
#define CAM_TASK_STACK             (4*1024)
#endif

static const char *TAG = "cam_hal";
static cam_obj_t *cam_obj = NULL;
#if defined(CONFIG_CAMERA_PSRAM_DMA)
#define CAMERA_PSRAM_DMA_ENABLED CONFIG_CAMERA_PSRAM_DMA
#else
#define CAMERA_PSRAM_DMA_ENABLED 0
#endif

static volatile bool g_psram_dma_mode = CAMERA_PSRAM_DMA_ENABLED;
static portMUX_TYPE g_psram_dma_lock = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE g_frame_queue_lock = portMUX_INITIALIZER_UNLOCKED;
#define CAM_CAPTURE_IDLE BIT0

/* At top of cam_hal.c – one switch for noisy ISR prints */
#ifndef CAM_LOG_SPAM_EVERY_FRAME
#define CAM_LOG_SPAM_EVERY_FRAME 0   /* set to 1 to restore old behaviour */
#endif

/* Number of bytes copied to SRAM for SOI validation when capturing
 * directly to PSRAM. Tunable to probe more of the frame start if needed. */
#ifndef CAM_SOI_PROBE_BYTES
#define CAM_SOI_PROBE_BYTES 32
#endif
/*
 * PSRAM DMA may bypass the CPU cache. Always call esp_cache_msync() on
 * PSRAM regions that the CPU will read so cached reads see the data written
 * by DMA.
 */

static inline size_t dcache_line_size(void)
{
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    /* cache_hal_get_cache_line_size() added extra argument from IDF 5.2 */
    size_t line = cache_hal_get_cache_line_size(CACHE_LL_LEVEL_EXT_MEM, CACHE_TYPE_DATA);
    return line ? line : 32;
#elif CONFIG_IDF_TARGET_ESP32S3 && defined(CONFIG_ESP32S3_DATA_CACHE_LINE_SIZE)
    return CONFIG_ESP32S3_DATA_CACHE_LINE_SIZE;
#elif CONFIG_IDF_TARGET_ESP32S2 && CONFIG_ESP32S2_DATA_CACHE_LINE_16B
    return 16;
#else
    return 32;
#endif
}

/*
 * Invalidate CPU data cache lines that cover a region in PSRAM which
 * has just been written by DMA. This guarantees subsequent CPU reads
 * fetch the fresh data from PSRAM rather than stale cache contents.
 * Both address and length are aligned to the data cache line size.
 */
static inline void cam_drop_psram_cache(void *addr, size_t len)
{
    size_t line = dcache_line_size();
    uintptr_t start = (uintptr_t)addr & ~(line - 1);
    size_t sync_len = (len + ((uintptr_t)addr - start) + line - 1) & ~(line - 1);
    esp_cache_msync((void *)start, sync_len,
                    ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
}

/* Throttle repeated warnings printed from tight loops / ISRs.
 *
 * counter – static DRAM/IRAM uint16_t you pass in
 * first   – literal C string shown on first hit and as prefix of summaries
 */
#if CONFIG_LOG_DEFAULT_LEVEL >= 2
#define CAM_WARN_THROTTLE(counter, first)                                  \
    do {                                                                  \
        if (++(counter) == 1) {                                           \
            ESP_CAMERA_ETS_PRINTF(DRAM_STR("cam_hal: %s\r\n"), first);        \
        } else if ((counter) % 100 == 0) {                                \
            ESP_CAMERA_ETS_PRINTF(DRAM_STR("cam_hal: %s - 100 additional misses\r\n"), first); \
        }                                                                 \
        if ((counter) == 10000) (counter) = 1;                            \
    } while (0)
#else
#define CAM_WARN_THROTTLE(counter, first) do { (void)(counter); } while (0)
#endif

/* JPEG markers (byte-order independent). */
static const uint8_t JPEG_SOI_MARKER[] = {0xFF, 0xD8, 0xFF}; /* SOI = FF D8 FF */
#define JPEG_SOI_MARKER_LEN (3)
static const uint8_t JPEG_EOI_BYTES[] = {0xFF, 0xD9};        /* EOI = FF D9 */
#define JPEG_EOI_MARKER_LEN (2)

/* Compute the scan window for JPEG EOI detection in PSRAM. */
static inline size_t eoi_probe_window(size_t half, size_t frame_len)
{
    size_t w = half + (JPEG_EOI_MARKER_LEN - 1);
    return w > frame_len ? frame_len : w;
}

static int cam_verify_jpeg_soi(const uint8_t *inbuf, uint32_t length)
{
    static uint16_t warn_soi_miss_cnt = 0;
    if (length < JPEG_SOI_MARKER_LEN) {
        CAM_WARN_THROTTLE(warn_soi_miss_cnt,
                          "NO-SOI - JPEG start marker missing (len < 3b)");
        return -1;
    }

    for (uint32_t i = 0; i <= length - JPEG_SOI_MARKER_LEN; i++) {
        if (memcmp(&inbuf[i], JPEG_SOI_MARKER, JPEG_SOI_MARKER_LEN) == 0) {
            //ESP_LOGW(TAG, "SOI: %d", (int) i);
            return i;
        }
    }

    CAM_WARN_THROTTLE(warn_soi_miss_cnt,
                      "NO-SOI - JPEG start marker missing");
    return -1;
}

static int cam_verify_jpeg_eoi(const uint8_t *inbuf, uint32_t length, bool search_forward)
{
    if (length < JPEG_EOI_MARKER_LEN) {
        return -1;
    }

    if (search_forward) {
        /* Scan forward to honor the earliest marker in the buffer.
         * JPEG data is pseudo random, so
         * the first marker byte appears rarely; test four positions per load to
         * reduce memory traffic. */
        const uint8_t *pat = JPEG_EOI_BYTES;
        const uint32_t A = pat[0] * 0x01010101u;
        const uint32_t ONE = 0x01010101u;
        const uint32_t HIGH = 0x80808080u;
        uint32_t i = 0;
        while (i + 4 <= length) {
            uint32_t w;
            memcpy(&w, inbuf + i, 4); /* unaligned load is allowed */
            uint32_t x = w ^ A; /* identify bytes equal to first marker byte */
            uint32_t m = (~x & (x - ONE)) & HIGH; /* mask has high bit set for candidate bytes */
            while (m) { /* handle only candidates to avoid unnecessary memcmp calls */
                unsigned off = __builtin_ctz(m) >> 3;
                uint32_t pos = i + off;
                if (pos + JPEG_EOI_MARKER_LEN <= length &&
                    memcmp(inbuf + pos, pat, JPEG_EOI_MARKER_LEN) == 0) {
                    return pos;
                }
                m &= m - 1; /* clear processed candidate */
            }
            i += 4;
        }
        for (; i + JPEG_EOI_MARKER_LEN <= length; i++) {
            if (memcmp(inbuf + i, pat, JPEG_EOI_MARKER_LEN) == 0) {
                return i;
            }
        }
        return -1;
    }

    const uint8_t *dptr = inbuf + length - JPEG_EOI_MARKER_LEN;
    while (dptr >= inbuf) {
        if (memcmp(dptr, JPEG_EOI_BYTES, JPEG_EOI_MARKER_LEN) == 0) {
            return dptr - inbuf;
        }
        if (dptr == inbuf) {
            break;
        }
        dptr--;
    }
    return -1;
}

static bool cam_get_next_frame(int *frame_pos, bool needs_clean_buffer)
{
    portENTER_CRITICAL(&g_frame_queue_lock);
    int next = cam_obj->frames[*frame_pos].en ? *frame_pos : -1;
    if (next < 0 || (needs_clean_buffer && !cam_obj->frames[next].jpeg_clean)) {
        for (int i = 0; i < cam_obj->frame_cnt; ++i) {
            if (cam_obj->frames[i].en) {
                if (!needs_clean_buffer || cam_obj->frames[i].jpeg_clean) {
                    next = i;
                    break;
                }
                if (next < 0) {
                    next = i;
                }
            }
        }
    }
    portEXIT_CRITICAL(&g_frame_queue_lock);
    if (next < 0) {
        return false;
    }
    *frame_pos = next;
    return true;
}

void ll_cam_prepare_jpeg_staging(cam_obj_t *cam)
{
    // VSYNC may leave the last chunk partially written. DMA is stopped here.
    memset(cam->dma_buffer, 0, cam->dma_buffer_size);
    for (size_t i = 0; i < cam->dma_node_cnt; ++i) {
        ll_cam_dma_desc_rearm(&cam->dma[i]);
    }
}

static bool cam_prepare_jpeg_frame(cam_frame_t *frame)
{
    // VSYNC can stop DMA partway through the final chunk. Clear the
    // buffer before capture so its unwritten tail cannot contain an old EOI.
    uint8_t *buf = frame->fb.buf;
    memset(buf, 0, cam_obj->fb_size);
    if (esp_ptr_external_ram(buf)) {
        size_t line = dcache_line_size();
        size_t sync_len = (cam_obj->fb_size + line - 1) & ~(line - 1);
        esp_err_t err = esp_cache_msync(buf, sync_len, ESP_CACHE_MSYNC_FLAG_INVALIDATE);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to prepare PSRAM JPEG buffer: %s", esp_err_to_name(err));
            return false;
        }
    }
    if (ll_cam_uses_py260_direct_jpeg(cam_obj)) {
        for (size_t i = 0; i < cam_obj->dma_node_cnt; ++i) {
            ll_cam_dma_desc_rearm(&frame->dma[i]);
        }
    }
    frame->jpeg_clean = true;
    return true;
}

static size_t cam_direct_jpeg_vsync_len(const cam_frame_t *frame)
{
    size_t limit = cam_obj->fb_size;
    size_t node_size = cam_obj->dma_node_buffer_size;
    for (size_t i = 0; i < cam_obj->dma_node_cnt; ++i) {
        size_t length = ll_cam_dma_desc_get_length(&frame->dma[i]);
        if (length < node_size) {
            // A partial descriptor gives the final length. A zero length
            // can mean VSYNC arrived before the last descriptor was stored.
            size_t end = i * node_size + (length ? length : node_size);
            return end < limit ? end : limit;
        }
    }
    return limit;
}

static bool cam_reserve_capture(void)
{
    if (!cam_obj->capture_idle) {
        return true;
    }

    portENTER_CRITICAL(&g_frame_queue_lock);
    for (int i = 0; i < cam_obj->frame_cnt; ++i) {
        if (cam_obj->frames[i].loaned) {
            portEXIT_CRITICAL(&g_frame_queue_lock);
            return false;
        }
    }
    xEventGroupClearBits(cam_obj->capture_idle, CAM_CAPTURE_IDLE);
    portEXIT_CRITICAL(&g_frame_queue_lock);
    return true;
}

static void cam_finish_capture(void)
{
    if (cam_obj->capture_idle) {
        xEventGroupSetBits(cam_obj->capture_idle, CAM_CAPTURE_IDLE);
    }
}

static bool cam_start_frame(int *frame_pos, bool at_vsync)
{
    bool needs_clean_buffer = cam_obj->psram_mode && cam_obj->jpeg_mode;
    if (!cam_get_next_frame(frame_pos, needs_clean_buffer)) {
        return false;
    }

    cam_frame_t *frame = &cam_obj->frames[*frame_pos];
    if (needs_clean_buffer && !frame->jpeg_clean) {
        cam_prepare_jpeg_frame(frame);
        // DMA is stopped. Discard edges queued during preparation and
        // use the next VSYNC to start the transfer.
        xQueueReset(cam_obj->event_queue);
        return false;
    }

    if (!at_vsync || !cam_reserve_capture()) {
        return false;
    }
    portENTER_CRITICAL(&g_frame_queue_lock);
    bool paused = cam_obj->mode_changes != 0 || cam_obj->mode_unconfirmed ||
                  cam_obj->quality_unconfirmed;
    frame->stale = paused;
    portEXIT_CRITICAL(&g_frame_queue_lock);
    if (paused || !ll_cam_start(cam_obj, *frame_pos)) {
        cam_finish_capture();
        return false;
    }
    frame->jpeg_clean = false;
    ll_cam_do_vsync(cam_obj);
    uint64_t us = (uint64_t)esp_timer_get_time();
    frame->fb.timestamp.tv_sec = us / 1000000UL;
    frame->fb.timestamp.tv_usec = us % 1000000UL;
    return true;
}

void IRAM_ATTR ll_cam_send_event(cam_obj_t *cam, cam_event_t cam_event, BaseType_t * HPTaskAwoken)
{
    if (xQueueSendFromISR(cam->event_queue, (void *)&cam_event, HPTaskAwoken) != pdTRUE) {
        ll_cam_stop(cam);
        cam->state = CAM_STATE_IDLE;
#if CAM_LOG_SPAM_EVERY_FRAME
        const char *event = cam_event == CAM_VSYNC_EVENT ? DRAM_STR("VSYNC") :
                            cam_event == CAM_DMA_ERROR_EVENT ? DRAM_STR("DMA-ERR") : DRAM_STR("EOF");
        ESP_DRAM_LOGD(TAG, "EV-%s-OVF", event);
#else
        static uint16_t ovf_cnt = 0;
        CAM_WARN_THROTTLE(ovf_cnt, cam_event == CAM_VSYNC_EVENT ? DRAM_STR("EV-VSYNC-OVF") :
                                   cam_event == CAM_DMA_ERROR_EVENT ? DRAM_STR("EV-DMA-ERR-OVF") :
                                                                     DRAM_STR("EV-EOF-OVF"));
#endif
    }
}

static size_t cam_dma_chunk_output_size(void)
{
    return (cam_obj->dma_half_buffer_size * cam_obj->fb_bytes_per_pixel) /
           (cam_obj->dma_bytes_per_item * cam_obj->in_bytes_per_pixel);
}

static bool cam_release_frame(camera_fb_t *fb)
{
    for (int i = 0; i < cam_obj->frame_cnt; ++i) {
        if (&cam_obj->frames[i].fb == fb) {
            cam_obj->frames[i].loaned = false;
            cam_obj->frames[i].en = 1;
            return true;
        }
    }
    return false;
}

void cam_lock_settings(void)
{
    xSemaphoreTakeRecursive(cam_obj->mode_mutex, portMAX_DELAY);
}

void cam_unlock_settings(void)
{
    xSemaphoreGiveRecursive(cam_obj->mode_mutex);
}

void cam_begin_mode_change(void)
{
    cam_lock_settings();
    portENTER_CRITICAL(&g_frame_queue_lock);
    if (cam_obj->mode_changes++ == 0) {
        // An in-flight transfer can finish after the sensor has switched modes.
        // Release queued frames only. Readers keep ownership of their buffers.
        for (int i = 0; i < cam_obj->frame_cnt; ++i) {
            cam_obj->frames[i].stale = true;
        }
        camera_fb_t *fb;
        while (xQueueReceive(cam_obj->frame_buffer_queue, &fb, 0) == pdTRUE) {
            cam_release_frame(fb);
        }
    }
    portEXIT_CRITICAL(&g_frame_queue_lock);
}

// Independent of the nesting depth: ending a failed NVS restore must not
// restart capture if the sensor no longer has a known resolution.
void cam_set_mode_confirmed(bool confirmed)
{
    portENTER_CRITICAL(&g_frame_queue_lock);
    cam_obj->mode_unconfirmed = !confirmed;
    portEXIT_CRITICAL(&g_frame_queue_lock);
}

// A successful resolution change cannot confirm a failed quality write.
void cam_set_quality_confirmed(bool confirmed)
{
    portENTER_CRITICAL(&g_frame_queue_lock);
    cam_obj->quality_unconfirmed = !confirmed;
    portEXIT_CRITICAL(&g_frame_queue_lock);
}

void cam_end_mode_change(void)
{
    portENTER_CRITICAL(&g_frame_queue_lock);
    --cam_obj->mode_changes;
    portEXIT_CRITICAL(&g_frame_queue_lock);
    cam_unlock_settings();
}

static void cam_queue_frame(cam_frame_t *frame)
{
    camera_fb_t *fb = &frame->fb;
    portENTER_CRITICAL(&g_frame_queue_lock);
    if (frame->stale) {
        portEXIT_CRITICAL(&g_frame_queue_lock);
        return;
    }
    camera_set_frame_properties(fb);
    frame->en = 0;
    if (xQueueSend(cam_obj->frame_buffer_queue, &fb, 0) != pdTRUE) {
        camera_fb_t *old_fb;
        if (xQueueReceive(cam_obj->frame_buffer_queue, &old_fb, 0) == pdTRUE) {
            if (xQueueSend(cam_obj->frame_buffer_queue, &fb, 0) != pdTRUE) {
                frame->en = 1;
                ESP_CAMERA_ETS_PRINTF(DRAM_STR("cam_hal: FBQ-SND\r\n"));
            }
            cam_release_frame(old_fb);
        } else {
            frame->en = 1;
            ESP_CAMERA_ETS_PRINTF(DRAM_STR("cam_hal: FBQ-RCV\r\n"));
        }
    }
    portEXIT_CRITICAL(&g_frame_queue_lock);
}

//Copy frame from DMA dma_buffer to frame dma_buffer
static void cam_task(void *arg)
{
    int cnt = 0;
    int frame_pos = 0;
    const size_t pixels_per_dma = cam_dma_chunk_output_size();
    cam_obj->state = CAM_STATE_IDLE;
    cam_event_t cam_event = 0;

    xQueueReset(cam_obj->event_queue);

    while (1) {
        xQueueReceive(cam_obj->event_queue, (void *)&cam_event, portMAX_DELAY);
        DBG_PIN_SET(1);
        switch (cam_obj->state) {

            case CAM_STATE_IDLE: {
                // Queue overflow can stop DMA in the ISR before this task runs.
                cam_finish_capture();
                if (cam_event == CAM_VSYNC_EVENT || cam_event == CAM_FRAME_RETURNED_EVENT) {
                    if (cam_start_frame(&frame_pos, cam_event == CAM_VSYNC_EVENT)) {
                        cam_obj->frames[frame_pos].fb.len = 0;
                        cam_obj->state = CAM_STATE_READ_BUF;
                    }
                    cnt = 0;
                }
            }
            break;

            case CAM_STATE_READ_BUF: {
                camera_fb_t * frame_buffer_event = &cam_obj->frames[frame_pos].fb;
                if (cam_event == CAM_DMA_ERROR_EVENT) {
                    if (frame_buffer_event->len != cam_obj->fb_size) {
                        ll_cam_stop(cam_obj);
                        cam_finish_capture();
                        cam_obj->state = CAM_STATE_IDLE;
                    }
                } else if (cam_event == CAM_IN_SUC_EOF_EVENT) {
                    if(!cam_obj->psram_mode){
                        if (cam_obj->jpeg_mode && frame_buffer_event->len == cam_obj->fb_size) {
                            continue;
                        }
                        if (!cam_obj->jpeg_mode && cam_obj->fb_size < (frame_buffer_event->len + pixels_per_dma)) {
                            ESP_CAMERA_ETS_PRINTF(DRAM_STR("cam_hal: FB-OVF\r\n"));
                            ll_cam_stop(cam_obj);
                            continue;
                        }
                        size_t chunk_offset = (cnt % cam_obj->dma_half_buffer_cnt) * cam_obj->dma_half_buffer_size;
                        uint8_t *chunk = cam_obj->dma_buffer + chunk_offset;
                        size_t first_node = chunk_offset / cam_obj->dma_node_buffer_size;
                        size_t nodes = cam_obj->dma_half_buffer_size / cam_obj->dma_node_buffer_size;
                        if (cam_obj->jpeg_mode) {
                            // DMA cannot reuse a chunk until the CPU hands all its nodes back.
                            bool complete = true;
                            for (size_t i = 0; i < nodes; ++i) {
                                complete &= ll_cam_dma_desc_cpu_owned(&cam_obj->dma[first_node + i]);
                            }
                            if (!complete) {
                                ll_cam_stop(cam_obj);
                                cam_finish_capture();
                                cam_obj->state = CAM_STATE_IDLE;
                                continue;
                            }
                            __sync_synchronize();
                        }
                        frame_buffer_event->len += ll_cam_memcpy(cam_obj,
                            &frame_buffer_event->buf[frame_buffer_event->len],
                            chunk, cam_obj->dma_half_buffer_size);
                        if (cam_obj->jpeg_mode) {
                            if (frame_buffer_event->len >= cam_obj->fb_size) {
                                // Keep the prefix until VSYNC so a valid EOI survives trailing padding.
                                frame_buffer_event->len = cam_obj->fb_size;
                                ll_cam_stop(cam_obj);
                            } else {
                                memset(chunk, 0, cam_obj->dma_half_buffer_size);
                                // Publish the head last so the whole chunk is ready when DMA sees it.
                                for (size_t i = nodes; i > 0; --i) {
                                    ll_cam_dma_desc_rearm(&cam_obj->dma[first_node + i - 1]);
                                }
                            }
                        }
                    } else {
                        if (cam_obj->jpeg_mode) {
                            if (cnt >= cam_obj->dma_half_buffer_cnt) {
                                continue;
                            }
                        } else if (cnt + 1 >= cam_obj->frame_copy_cnt) {
                            ESP_CAMERA_ETS_PRINTF(DRAM_STR("cam_hal: DMA overflow\r\n"));
                            ll_cam_stop(cam_obj);
                            cam_obj->state = CAM_STATE_IDLE;
                            continue;
                        }
                    }

                    //Check for JPEG SOI in the first buffer. stop if not found
                    if (cam_obj->jpeg_mode && cnt == 0) {
                        if (cam_obj->psram_mode) {
                            /* dma_half_buffer_size already in BYTES (see ll_cam_memcpy()) */
                            size_t probe_len = cam_obj->dma_half_buffer_size;
                            /* clamp to avoid copying past the end of soi_probe */
                            if (probe_len > CAM_SOI_PROBE_BYTES) {
                                probe_len = CAM_SOI_PROBE_BYTES;
                            }
                            /* Invalidate cache lines for the DMA buffer before probing */
                            cam_drop_psram_cache(frame_buffer_event->buf, probe_len);

                            uint8_t soi_probe[CAM_SOI_PROBE_BYTES];
                            memcpy(soi_probe, frame_buffer_event->buf, probe_len);
                            int soi_off = cam_verify_jpeg_soi(soi_probe, probe_len);
                            if (soi_off != 0) {
                                static uint16_t warn_psram_soi_cnt = 0;
                                if (soi_off > 0) {
                                    CAM_WARN_THROTTLE(warn_psram_soi_cnt,
                                                      "NO-SOI - JPEG start marker not at pos 0 (PSRAM)");
                                } else {
                                    CAM_WARN_THROTTLE(warn_psram_soi_cnt,
                                                      "NO-SOI - JPEG start marker missing (PSRAM)");
                                }
                                ll_cam_stop(cam_obj);
                                cam_finish_capture();
                                cam_obj->state = CAM_STATE_IDLE;
                                continue;
                            }
                        } else {
                            int soi_off = cam_verify_jpeg_soi(frame_buffer_event->buf, frame_buffer_event->len);
                            if (soi_off != 0) {
                                static uint16_t warn_soi_bad_cnt = 0;
                                if (soi_off > 0) {
                                    CAM_WARN_THROTTLE(warn_soi_bad_cnt,
                                                      "NO-SOI - JPEG start marker not at pos 0");
                                } else {
                                    CAM_WARN_THROTTLE(warn_soi_bad_cnt,
                                                      "NO-SOI - JPEG start marker missing");
                                }
                                ll_cam_stop(cam_obj);
                                cam_finish_capture();
                                cam_obj->state = CAM_STATE_IDLE;
                                continue;
                            }
                        }
                    }

                    cnt++;

                } else if (cam_event == CAM_VSYNC_EVENT) {
                    //DBG_PIN_SET(1);
                    ll_cam_stop(cam_obj);

                    // A small JPEG may fit entirely in the first partial SRAM chunk.
                    bool first_partial = !cnt && cam_obj->jpeg_mode && !cam_obj->psram_mode;
                    {
                        if (cam_obj->jpeg_mode) {
                            if (!cam_obj->psram_mode) {
                                // VSYNC can leave a partial DMA chunk containing the JPEG EOI.
                                // The allocation has room for a full copy; only expose bytes
                                // within the configured JPEG capacity to the marker search.
                                if (frame_buffer_event->len < cam_obj->fb_size) {
                                    frame_buffer_event->len += ll_cam_memcpy(cam_obj,
                                        &frame_buffer_event->buf[frame_buffer_event->len],
                                        &cam_obj->dma_buffer[(cnt % cam_obj->dma_half_buffer_cnt) * cam_obj->dma_half_buffer_size],
                                        cam_obj->dma_half_buffer_size);
                                    if (frame_buffer_event->len > cam_obj->fb_size) {
                                        frame_buffer_event->len = cam_obj->fb_size;
                                    }
                                }
                            }
                            cnt++;
                        }

                        bool frame_valid = !first_partial ||
                            cam_verify_jpeg_soi(frame_buffer_event->buf, frame_buffer_event->len) == 0;

                        if (cam_obj->psram_mode) {
                            if (cam_obj->jpeg_mode) {
                                if (ll_cam_uses_py260_direct_jpeg(cam_obj)) {
                                    frame_buffer_event->len = cam_direct_jpeg_vsync_len(&cam_obj->frames[frame_pos]);
                                } else {
                                    size_t bytes = (size_t)cnt * cam_obj->dma_half_buffer_size;
                                    frame_buffer_event->len = bytes < cam_obj->fb_size ? bytes : cam_obj->fb_size;
                                }
                            } else {
                                frame_buffer_event->len = cam_obj->recv_size;
#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S31
                                /* In this mode the DMA writes the frame straight into the frame
                                 * buffer and the driver never sees the individual transfers:
                                 * in_suc_eof is not enabled for this combination (see
                                 * ll_cam_start()), so cnt stays 0 and the transfer count the
                                 * non-PSRAM path uses to validate a frame does not exist here.
                                 *
                                 * What the DMA did write is still visible in the descriptors it
                                 * was given: the hardware marks a descriptor only once it has
                                 * been filled completely, so a transfer that stopped early
                                 * leaves the trailing descriptors empty. Reporting recv_size
                                 * unconditionally handed such truncated frames to the
                                 * application as if they were complete, which is silent
                                 * corruption for the consumer. Check the chain and drop the
                                 * frame instead: a dropped frame is a visible failure, a
                                 * truncated one is not. */
                                size_t written = 0, capacity = 0;
                                for (uint32_t i = 0; i < cam_obj->dma_node_cnt; i++) {
                                    written += ll_cam_dma_desc_get_length(&cam_obj->frames[frame_pos].dma[i]);
                                    capacity += ll_cam_dma_desc_get_size(&cam_obj->frames[frame_pos].dma[i]);
                                }
                                if (written < capacity) {
                                    static uint16_t warn_psram_short_cnt = 0;
                                    frame_valid = false;
                                    CAM_WARN_THROTTLE(warn_psram_short_cnt,
                                                      "FB-SIZE: incomplete frame (PSRAM), dropped");
                                }
#endif
                            }
                        } else if (!cam_obj->jpeg_mode) {
                            if (frame_buffer_event->len != cam_obj->fb_size) {
                                frame_valid = false;
                                ESP_CAMERA_ETS_PRINTF(DRAM_STR("cam_hal: FB-SIZE: %u != %u\r\n"), frame_buffer_event->len, (unsigned) cam_obj->fb_size);
                            }
                        }
                        if (frame_valid) {
                            cam_queue_frame(&cam_obj->frames[frame_pos]);
                        }
                    }

                    cam_finish_capture();
                    // Finishing the PY260 transfer and publishing the frame
                    // can consume the VSYNC blanking interval. Prepare the other
                    // buffer now, but let the reader claim the JPEG before a
                    // fresh VSYNC can reserve DMA again.
                    if (!cam_start_frame(&frame_pos, !cam_obj->large_py260_jpeg)) {
                        cam_obj->state = CAM_STATE_IDLE;
                    } else {
                        cam_obj->frames[frame_pos].fb.len = 0;
                    }
                    cnt = 0;
                }
            }
            break;
        }
        DBG_PIN_SET(0);
    }
}

static cam_dma_desc_t * allocate_dma_descriptors(uint32_t count, uint16_t size, uint8_t * buffer,
                                                 bool circular)
{
    cam_dma_desc_t *dma = (cam_dma_desc_t *)heap_caps_aligned_alloc(alignof(cam_dma_desc_t), count * sizeof(cam_dma_desc_t), MALLOC_CAP_DMA);
    if (dma == NULL) {
        return dma;
    }

    for (int x = 0; x < count; x++) {
        cam_dma_desc_t *next = x + 1 < count ? &dma[x + 1] : (circular ? dma : NULL);
        ll_cam_dma_desc_init(&dma[x], size, buffer + size * x, next);
    }
    return dma;
}

static esp_err_t cam_dma_config(const camera_config_t *config)
{
    bool ret = ll_cam_dma_sizes(cam_obj);
    if (0 == ret) {
        return ESP_FAIL;
    }

    if (cam_obj->psram_mode && cam_obj->jpeg_mode) {
        // A finite chain covers the final partial chunk without wrapping and overwriting the SOI.
        size_t chunk_size = cam_obj->dma_half_buffer_size;
        size_t chunks = (cam_obj->recv_size - 1) / chunk_size + 1;
        CAM_CHECK(chunks <= SIZE_MAX / chunk_size, "JPEG buffer too large", ESP_ERR_INVALID_SIZE);
        cam_obj->dma_buffer_size = chunks * chunk_size;
        cam_obj->dma_half_buffer_cnt = chunks;
    }
    cam_obj->dma_node_cnt = (cam_obj->dma_buffer_size) / cam_obj->dma_node_buffer_size; // Number of DMA nodes
    cam_obj->frame_copy_cnt = cam_obj->recv_size / cam_obj->dma_half_buffer_size; // Number of interrupted copies, ping-pong copy
    if (cam_obj->psram_mode) {
        cam_obj->frame_copy_cnt++;
    }

    ESP_LOGI(TAG, "buffer_size: %d, half_buffer_size: %d, node_buffer_size: %d, node_cnt: %d, total_cnt: %d",
             (int) cam_obj->dma_buffer_size, (int) cam_obj->dma_half_buffer_size, (int) cam_obj->dma_node_buffer_size,
             (int) cam_obj->dma_node_cnt, (int) cam_obj->frame_copy_cnt);

    cam_obj->frames = (cam_frame_t *)heap_caps_aligned_calloc(alignof(cam_frame_t), 1, cam_obj->frame_cnt * sizeof(cam_frame_t), MALLOC_CAP_DEFAULT);
    CAM_CHECK(cam_obj->frames != NULL, "frames malloc failed", ESP_FAIL);

    size_t fb_align = 16;
    size_t fb_size = cam_obj->fb_size;
    if (cam_obj->psram_mode) {
        size_t dma_align = ll_cam_get_dma_align(cam_obj);
        size_t cache_align = dcache_line_size();
        fb_align = dma_align > cache_align ? dma_align : cache_align;
        if (cam_obj->fb_size < cam_obj->recv_size) {
            fb_size = cam_obj->recv_size;
        }
        fb_size = cam_obj->jpeg_mode ? cam_obj->dma_buffer_size : fb_size + cam_obj->dma_half_buffer_size;
    } else if (cam_obj->jpeg_mode) {
        size_t chunk_size = cam_dma_chunk_output_size();
        size_t remainder = fb_size % chunk_size;
        if (remainder != 0) {
            CAM_CHECK(fb_size <= SIZE_MAX - (chunk_size - remainder), "JPEG buffer too large", ESP_ERR_INVALID_SIZE);
            fb_size += chunk_size - remainder;
        }
    }

    /* Cache invalidation may round either end of the range out to a full line. */
    CAM_CHECK(fb_size <= SIZE_MAX - (fb_align - 1), "Frame buffer too large", ESP_ERR_INVALID_SIZE);
    size_t alloc_size = (fb_size + fb_align - 1) & ~(fb_align - 1);
    uint32_t _caps = MALLOC_CAP_8BIT;
    if (CAMERA_FB_IN_DRAM == config->fb_location) {
        _caps |= MALLOC_CAP_INTERNAL;
    } else {
        _caps |= MALLOC_CAP_SPIRAM;
    }
    for (int x = 0; x < cam_obj->frame_cnt; x++) {
        cam_obj->frames[x].dma = NULL;
        cam_obj->frames[x].en = 0;
        ESP_LOGI(TAG, "Allocating %d Byte frame buffer in %s", alloc_size, _caps & MALLOC_CAP_SPIRAM ? "PSRAM" : "OnBoard RAM");
        cam_obj->frames[x].fb.buf = heap_caps_aligned_alloc(fb_align, alloc_size, _caps);
        CAM_CHECK(cam_obj->frames[x].fb.buf != NULL, "frame buffer malloc failed", ESP_ERR_NO_MEM);
        if (cam_obj->psram_mode) {
            ESP_LOGI(TAG, "Frame[%d]: Alignment: %u, Addr: 0x%08X", x, (unsigned)fb_align, (unsigned)cam_obj->frames[x].fb.buf);
            cam_obj->frames[x].dma = allocate_dma_descriptors(cam_obj->dma_node_cnt, cam_obj->dma_node_buffer_size,
                                                              cam_obj->frames[x].fb.buf, !cam_obj->jpeg_mode);
            CAM_CHECK(cam_obj->frames[x].dma != NULL, "frame dma malloc failed", ESP_ERR_NO_MEM);
            if (cam_obj->jpeg_mode && !cam_prepare_jpeg_frame(&cam_obj->frames[x])) {
                return ESP_FAIL;
            }
        }
        cam_obj->frames[x].en = 1;
    }

    if (!cam_obj->psram_mode) {
        cam_obj->dma_buffer = (uint8_t *)heap_caps_malloc(cam_obj->dma_buffer_size * sizeof(uint8_t), MALLOC_CAP_DMA);
        if(NULL == cam_obj->dma_buffer) {
            ESP_LOGE(TAG,"%s(%d): DMA buffer %d Byte malloc failed, the current largest free block:%d Byte", __FUNCTION__, __LINE__,
                     (int) cam_obj->dma_buffer_size, (int) heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
            return ESP_FAIL;
        }

        cam_obj->dma = allocate_dma_descriptors(cam_obj->dma_node_cnt, cam_obj->dma_node_buffer_size,
                                                cam_obj->dma_buffer, true);
        CAM_CHECK(cam_obj->dma != NULL, "dma malloc failed", ESP_FAIL);
    }

    return ESP_OK;
}

static void cam_free_dma_buffers(void)
{
    free(cam_obj->dma);
    cam_obj->dma = NULL;
    free(cam_obj->dma_buffer);
    cam_obj->dma_buffer = NULL;
    if (cam_obj->frames) {
        for (int x = 0; x < cam_obj->frame_cnt; x++) {
            free(cam_obj->frames[x].fb.buf);
            free(cam_obj->frames[x].dma);
        }
        free(cam_obj->frames);
        cam_obj->frames = NULL;
    }
}

esp_err_t cam_init(const camera_config_t *config)
{
    CAM_CHECK(NULL != config, "config pointer is invalid", ESP_ERR_INVALID_ARG);

    esp_err_t ret = ESP_OK;
    cam_obj = (cam_obj_t *)heap_caps_calloc(1, sizeof(cam_obj_t), MALLOC_CAP_DMA);
    CAM_CHECK(NULL != cam_obj, "lcd_cam object malloc error", ESP_ERR_NO_MEM);

    cam_obj->swap_data = 0;
    cam_obj->vsync_pin = config->pin_vsync;
    cam_obj->vsync_invert = true;

    ll_cam_set_pin(cam_obj, config);
    ret = ll_cam_config(cam_obj, config);
    CAM_CHECK_GOTO(ret == ESP_OK, "ll_cam initialize failed", err);

#if CAMERA_DBG_PIN_ENABLE
    PIN_FUNC_SELECT(GPIO_PIN_MUX_REG[DBG_PIN_NUM], PIN_FUNC_GPIO);
    gpio_set_direction(DBG_PIN_NUM, GPIO_MODE_OUTPUT);
    gpio_set_pull_mode(DBG_PIN_NUM, GPIO_FLOATING);
#endif

    ESP_LOGI(TAG, "cam init ok");
    return ESP_OK;

err:
    free(cam_obj);
    cam_obj = NULL;
    return ESP_FAIL;
}

esp_err_t cam_config(const camera_config_t *config, framesize_t frame_size, uint16_t sensor_pid,
                     size_t min_jpeg_buffer_size, size_t py260_jpeg_threshold)
{
    CAM_CHECK(NULL != config, "config pointer is invalid", ESP_ERR_INVALID_ARG);
    esp_err_t ret = ESP_OK;

    ret = ll_cam_set_sample_mode(cam_obj, (pixformat_t)config->pixel_format, config->xclk_freq_hz, sensor_pid);
    CAM_CHECK_GOTO(ret == ESP_OK, "ll_cam_set_sample_mode failed", err);
    
    cam_obj->jpeg_mode = config->pixel_format == PIXFORMAT_JPEG;
#if CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S31
    cam_obj->psram_mode = g_psram_dma_mode;
#else
    cam_obj->psram_mode = false;
#endif
    cam_obj->frame_cnt = config->fb_count;
    cam_obj->width = resolution[frame_size].width;
    cam_obj->height = resolution[frame_size].height;

    if(cam_obj->jpeg_mode){
        if (config->jpeg_buffer_size > 0) {
            cam_obj->recv_size = config->jpeg_buffer_size;
        } else {
#ifdef CONFIG_CAMERA_JPEG_MODE_FRAME_SIZE_AUTO
            cam_obj->recv_size = cam_obj->width * cam_obj->height / 5;
#else
            cam_obj->recv_size = CONFIG_CAMERA_JPEG_MODE_FRAME_SIZE;
#endif
        }
        cam_obj->fb_size = cam_obj->recv_size;
        cam_obj->large_py260_jpeg = py260_jpeg_threshold &&
            (config->jpeg_quality == 0 || cam_obj->fb_size >= py260_jpeg_threshold);
        if (cam_obj->large_py260_jpeg && cam_obj->frame_cnt > 2) {
            cam_obj->psram_mode = false;
        }
        if (ll_cam_uses_py260_direct_jpeg(cam_obj)) {
            ESP_LOGI(TAG, "PY260 5 MP JPEG DMA directly to PSRAM with VSYNC EOF");
        } else if (cam_obj->large_py260_jpeg) {
            ESP_LOGI(TAG, "Staging PY260 5 MP JPEG DMA in SRAM");
        }
    } else {
        cam_obj->recv_size = cam_obj->width * cam_obj->height * cam_obj->in_bytes_per_pixel;
        cam_obj->fb_size = cam_obj->width * cam_obj->height * cam_obj->fb_bytes_per_pixel;
    }
    ESP_LOGI(TAG, "PSRAM DMA mode %s", cam_obj->psram_mode ? "enabled" : "disabled");

    ret = cam_dma_config(config);
    while (ret == ESP_ERR_NO_MEM && min_jpeg_buffer_size > 0 && cam_obj->fb_size > min_jpeg_buffer_size) {
        // Heap totals do not guarantee that all frame buffers fit in contiguous blocks.
        // Release every partial allocation before trying a smaller capacity.
        cam_free_dma_buffers();
        size_t smaller = cam_obj->fb_size - ((cam_obj->fb_size - 1) / 4 + 1);
        cam_obj->fb_size = smaller > min_jpeg_buffer_size ? smaller : min_jpeg_buffer_size;
        cam_obj->recv_size = cam_obj->fb_size;
        ESP_LOGW(TAG, "Retrying JPEG frame buffer allocation at %zu bytes per frame", cam_obj->fb_size);
        ret = cam_dma_config(config);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "cam_dma_config failed");
        cam_deinit();
        return ret;
    }

    size_t queue_size = cam_obj->dma_half_buffer_cnt - 1;
    if (queue_size == 0) {
        queue_size = 1;
    }
    cam_obj->event_queue = xQueueCreate(queue_size, sizeof(cam_event_t));
    CAM_CHECK_GOTO(cam_obj->event_queue != NULL, "event_queue create failed", err);

    size_t frame_buffer_queue_len = cam_obj->frame_cnt;
    if (config->grab_mode == CAMERA_GRAB_LATEST && cam_obj->frame_cnt > 1) {
        frame_buffer_queue_len = cam_obj->frame_cnt - 1;
    }
    cam_obj->frame_buffer_queue = xQueueCreate(frame_buffer_queue_len, sizeof(camera_fb_t*));
    CAM_CHECK_GOTO(cam_obj->frame_buffer_queue != NULL, "frame_buffer_queue create failed", err);

    if (cam_obj->large_py260_jpeg && cam_obj->frame_cnt > 1) {
        // Keep application reads of a loaned PSRAM frame out of the DMA capture window.
        cam_obj->capture_idle = xEventGroupCreate();
        CAM_CHECK_GOTO(cam_obj->capture_idle != NULL, "DMA idle event group create failed", err);
        cam_finish_capture();
    }

    cam_obj->mode_mutex = xSemaphoreCreateRecursiveMutex();
    CAM_CHECK_GOTO(cam_obj->mode_mutex != NULL, "settings mutex create failed", err);

    ret = ll_cam_init_isr(cam_obj);
    CAM_CHECK_GOTO(ret == ESP_OK, "cam intr alloc failed", err);


#if CONFIG_CAMERA_CORE0
    xTaskCreatePinnedToCore(cam_task, "cam_task", CAM_TASK_STACK, NULL, configMAX_PRIORITIES - 2, &cam_obj->task_handle, 0);
#elif CONFIG_CAMERA_CORE1
    xTaskCreatePinnedToCore(cam_task, "cam_task", CAM_TASK_STACK, NULL, configMAX_PRIORITIES - 2, &cam_obj->task_handle, 1);
#else
    xTaskCreate(cam_task, "cam_task", CAM_TASK_STACK, NULL, configMAX_PRIORITIES - 2, &cam_obj->task_handle);
#endif

    ESP_LOGI(TAG, "cam config ok");
    return ESP_OK;

err:
    cam_deinit();
    return ESP_FAIL;
}

esp_err_t cam_deinit(void)
{
    if (!cam_obj) {
        return ESP_FAIL;
    }

    cam_stop();
    if (cam_obj->task_handle) {
        vTaskDelete(cam_obj->task_handle);
    }
    if (cam_obj->event_queue) {
        vQueueDelete(cam_obj->event_queue);
    }
    if (cam_obj->frame_buffer_queue) {
        vQueueDelete(cam_obj->frame_buffer_queue);
    }
    if (cam_obj->capture_idle) {
        vEventGroupDelete(cam_obj->capture_idle);
    }

    if (cam_obj->mode_mutex) {
        vSemaphoreDelete(cam_obj->mode_mutex);
    }
    ll_cam_deinit(cam_obj);

    cam_free_dma_buffers();

    free(cam_obj);
    cam_obj = NULL;
    return ESP_OK;
}

void cam_stop(void)
{
    ll_cam_vsync_intr_enable(cam_obj, false);
    ll_cam_stop(cam_obj);
}

void cam_start(void)
{
    ll_cam_vsync_intr_enable(cam_obj, true);
}

static BaseType_t cam_receive_frame(camera_fb_t **fb, TickType_t wait)
{
    if (!cam_obj->capture_idle) {
        return xQueueReceive(cam_obj->frame_buffer_queue, fb, wait);
    }

    if (xQueuePeek(cam_obj->frame_buffer_queue, fb, wait) != pdTRUE) {
        return pdFALSE;
    }
    portENTER_CRITICAL(&g_frame_queue_lock);
    BaseType_t result = xQueueReceive(cam_obj->frame_buffer_queue, fb, 0);
    if (result == pdTRUE && *fb) {
        // The frame buffer is the first member of cam_frame_t.
        ((cam_frame_t *)*fb)->loaned = true;
    }
    portEXIT_CRITICAL(&g_frame_queue_lock);
    return result;
}

camera_fb_t *cam_take(TickType_t timeout)
{
    camera_fb_t *dma_buffer = NULL;
    const TickType_t start = xTaskGetTickCount();
#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S31
    uint16_t dma_reset_counter = 0;
    static const uint8_t MAX_GDMA_RESETS = 3;
#else
    /* throttle repeated NULL frame warnings */
    static uint16_t warn_null_cnt = 0;
#endif
    /* throttle repeated NO-EOI warnings */
    static uint16_t warn_eoi_miss_cnt = 0;
    unsigned missed_soi = 0, missed_eoi = 0, idle_timeouts = 0;

    for (;;)
    {
        TickType_t elapsed = xTaskGetTickCount() - start; /* TickType_t is unsigned so rollover is safe */
        if (elapsed >= timeout) {
            if (ll_cam_uses_py260_direct_jpeg(cam_obj)) {
                ESP_CAMERA_ETS_PRINTF(DRAM_STR("PY260 timeout: missing SOI=%u, missing EOI=%u, DMA idle timeouts=%u\r\n"),
                         missed_soi, missed_eoi, idle_timeouts);
            } else {
                ESP_LOGW(TAG, "Failed to get frame: timeout");
            }
            return NULL;
        }
        TickType_t remaining = timeout - elapsed;

        if (cam_receive_frame(&dma_buffer, remaining) != pdTRUE) {
            continue;
        }

        if (!dma_buffer) {
            /* Work-around for ESP32-S3 GDMA freeze when Wi-Fi STA starts.
             * See esp32-camera commit 984999f (issue #620). */
#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S31
            if (dma_reset_counter < MAX_GDMA_RESETS) {
                ll_cam_dma_reset(cam_obj);
                dma_reset_counter++;
                continue; /* retry with queue timeout */
            }
            if (dma_reset_counter == MAX_GDMA_RESETS) {
                ESP_CAMERA_ETS_PRINTF(DRAM_STR("cam_hal: Giving up GDMA reset after %u tries\r\n"),
                                     (unsigned) dma_reset_counter);
                dma_reset_counter++; /* suppress further logs */
            }
#else
            /* Early warning for misbehaving sensors on other chips */
            CAM_WARN_THROTTLE(warn_null_cnt,
                              "Unexpected NULL frame on " CONFIG_IDF_TARGET);
#endif
            vTaskDelay(1); /* immediate yield once resets are done */
            continue;             /* go to top of loop */
        }

        if (cam_obj->capture_idle) {
            elapsed = xTaskGetTickCount() - start;
            remaining = elapsed < timeout ? timeout - elapsed : 0;
            EventBits_t bits = xEventGroupWaitBits(cam_obj->capture_idle, CAM_CAPTURE_IDLE,
                                                  pdFALSE, pdTRUE, remaining);
            if (!(bits & CAM_CAPTURE_IDLE)) {
                idle_timeouts++;
                cam_give(dma_buffer);
                continue;
            }
        }

        if (cam_obj->jpeg_mode) {
            /* find the end marker for JPEG. Data after that can be discarded */
            int offset_e = -1;
            if (cam_obj->psram_mode) {
                // VSYNC may precede the first EOF, skipping the early SOI check.
                if (dma_buffer->len < JPEG_SOI_MARKER_LEN) {
                    missed_soi++;
                    cam_give(dma_buffer);
                    continue;
                }
                cam_drop_psram_cache(dma_buffer->buf, JPEG_SOI_MARKER_LEN);
                if (cam_verify_jpeg_soi(dma_buffer->buf, JPEG_SOI_MARKER_LEN) != 0) {
                    missed_soi++;
                    cam_give(dma_buffer);
                    continue;
                }
                /* Search forward from (JPEG_EOI_MARKER_LEN - 1) bytes before the final
                 * DMA block to pick the earliest EOI in the last DMA node. */
                size_t probe_len = eoi_probe_window(cam_obj->dma_node_buffer_size,
                                                   dma_buffer->len);
                if (probe_len < JPEG_EOI_MARKER_LEN) {
                    goto skip_eoi_check;
                }
                uint8_t *probe_start = dma_buffer->buf + dma_buffer->len - probe_len;
                cam_drop_psram_cache(probe_start, probe_len);
                int off = cam_verify_jpeg_eoi(probe_start, probe_len, true);
                if (off >= 0) {
                    offset_e = dma_buffer->len - probe_len + off;
                }
                if (offset_e < 0) {
                    /* Fallback for sensors that pad the frame past the EOI.  The OV3660 appends
                     * ~2.2-2.9 kB of zeros after the end marker, so it lands outside the narrow
                     * tail probe above and every frame would be discarded as NO-EOI.  Re-scan the
                     * whole frame with the same backward search the non-PSRAM path uses; the last
                     * marker before the zero padding is the real EOI. Any bytes left
                     * unwritten by DMA were zeroed before capture. */
                    cam_drop_psram_cache(dma_buffer->buf, dma_buffer->len);
                    offset_e = cam_verify_jpeg_eoi(dma_buffer->buf, dma_buffer->len, false);
                }
            } else {
                offset_e = cam_verify_jpeg_eoi(dma_buffer->buf, dma_buffer->len, false);
            }

            if (offset_e >= 0) {
                dma_buffer->len = offset_e + JPEG_EOI_MARKER_LEN;
                if (cam_obj->psram_mode) {
                    /* DMA may bypass cache, ensure full frame is visible */
                    cam_drop_psram_cache(dma_buffer->buf, dma_buffer->len);
                }
                return dma_buffer;
            }

skip_eoi_check:
            missed_eoi++;
            CAM_WARN_THROTTLE(warn_eoi_miss_cnt,
                              "NO-EOI - JPEG end marker missing");
            cam_give(dma_buffer);
            continue; /* wait for another frame */
        } else if (cam_obj->psram_mode &&
                   cam_obj->in_bytes_per_pixel != cam_obj->fb_bytes_per_pixel) {
            /* currently used only for YUV to GRAYSCALE */
            dma_buffer->len = ll_cam_memcpy(cam_obj, dma_buffer->buf, dma_buffer->buf, dma_buffer->len);
        }

        if (cam_obj->psram_mode) {
            /* DMA may bypass cache, ensure full frame is visible to the app */
            cam_drop_psram_cache(dma_buffer->buf, dma_buffer->len);
        }

        return dma_buffer;
    }
}

static void cam_notify_frame_returned(void)
{
    if (ll_cam_uses_py260_direct_jpeg(cam_obj)) {
        // A pending VSYNC can also handle the return if the queue is full.
        cam_event_t event = CAM_FRAME_RETURNED_EVENT;
        xQueueSend(cam_obj->event_queue, &event, 0);
    }
}

void cam_give(camera_fb_t *dma_buffer)
{
    // Prepare ordinary JPEG buffers while still exclusively held by the reader.
    // The capture task can then reuse them on the very next VSYNC. Keep large
    // PY260 clears on the capture task, outside its DMA transfer window.
    if (cam_obj->psram_mode && cam_obj->jpeg_mode && !cam_obj->large_py260_jpeg) {
        for (int i = 0; i < cam_obj->frame_cnt; ++i) {
            if (&cam_obj->frames[i].fb == dma_buffer) {
                cam_prepare_jpeg_frame(&cam_obj->frames[i]);
                break;
            }
        }
    }
    portENTER_CRITICAL(&g_frame_queue_lock);
    bool released = cam_release_frame(dma_buffer);
    portEXIT_CRITICAL(&g_frame_queue_lock);
    if (released) {
        cam_notify_frame_returned();
    }
}

void cam_give_all(void) {
    portENTER_CRITICAL(&g_frame_queue_lock);
    xQueueReset(cam_obj->frame_buffer_queue);
    for (int x = 0; x < cam_obj->frame_cnt; x++) {
        cam_obj->frames[x].loaned = false;
        cam_obj->frames[x].en = 1;
    }
    portEXIT_CRITICAL(&g_frame_queue_lock);
    cam_notify_frame_returned();
}

bool cam_get_available_frames(void)
{
    if (cam_obj->capture_idle &&
        !(xEventGroupGetBits(cam_obj->capture_idle) & CAM_CAPTURE_IDLE)) {
        return false;
    }
    return 0 < uxQueueMessagesWaiting(cam_obj->frame_buffer_queue);
}

size_t cam_get_fb_size(void)
{
    return cam_obj ? cam_obj->fb_size : 0;
}

void cam_set_psram_mode(bool enable)
{
    portENTER_CRITICAL(&g_psram_dma_lock);
    g_psram_dma_mode = enable;
    portEXIT_CRITICAL(&g_psram_dma_lock);
}

bool cam_get_psram_mode(void)
{
    return g_psram_dma_mode;
}
