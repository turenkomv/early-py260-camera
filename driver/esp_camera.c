// Copyright 2015-2016 Espressif Systems (Shanghai) PTE LTD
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
#include <stdlib.h>
#include <string.h>
#include "time.h"
#include "sys/time.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "sensor.h"
#include "sccb.h"
#include "cam_hal.h"
#include "esp_camera.h"
#include "xclk.h"
#if CONFIG_OV2640_SUPPORT
#include "ov2640.h"
#endif
#if CONFIG_OV7725_SUPPORT
#include "ov7725.h"
#endif
#if CONFIG_OV3660_SUPPORT
#include "ov3660.h"
#endif
#if CONFIG_OV3640_SUPPORT
#include "ov3640.h"
#endif
#if CONFIG_OV5640_SUPPORT
#include "ov5640.h"
#endif
#if CONFIG_NT99141_SUPPORT
#include "nt99141.h"
#endif
#if CONFIG_OV7670_SUPPORT
#include "ov7670.h"
#endif
#if CONFIG_GC2145_SUPPORT
#include "gc2145.h"
#endif
#if CONFIG_GC032A_SUPPORT
#include "gc032a.h"
#endif
#if CONFIG_GC0308_SUPPORT
#include "gc0308.h"
#endif
#if CONFIG_BF3005_SUPPORT
#include "bf3005.h"
#endif
#if CONFIG_BF20A6_SUPPORT
#include "bf20a6.h"
#endif
#if CONFIG_SC101IOT_SUPPORT
#include "sc101iot.h"
#endif
#if CONFIG_SC030IOT_SUPPORT
#include "sc030iot.h"
#endif
#if CONFIG_SC031GS_SUPPORT
#include "sc031gs.h"
#endif
#if CONFIG_MEGA_CCM_SUPPORT
#include "mega_ccm.h"
#endif
#if CONFIG_HM1055_SUPPORT
#include "hm1055.h"
#endif
#if CONFIG_HM0360_SUPPORT
#include "hm0360.h"
#endif

#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_ARDUHAL_ESP_LOG)
#include "esp32-hal-log.h"
#define TAG ""
#else
#include "esp_log.h"
static const char *TAG = "camera";
#endif

typedef struct {
    sensor_t sensor;
    camera_fb_t fb;
    framesize_t capture_framesize;
#if CONFIG_MEGA_CCM_SUPPORT
    bool py260_high_quality_configured;
#if CONFIG_CAMERA_PY260_SLOW_CAPTURE
    bool py260_slow_capture;
#endif
#endif
} camera_state_t;

typedef struct {
    camera_status_t status;
    uint8_t pixformat;
} camera_nvs_profile_t;

static const char *CAMERA_PROFILE_NVS_KEY = "profile_v3";
static const char *CAMERA_SENSOR_NVS_KEY = "sensor";
static const char *CAMERA_PIXFORMAT_NVS_KEY = "pixformat";
static camera_state_t *s_state = NULL;
static camera_config_t s_saved_config;

#if CONFIG_MEGA_CCM_SUPPORT
int esp32_camera_mega_ccm_change_mode(sensor_t *sensor, framesize_t size, bool configure_jpeg)
{
    framesize_t previous = sensor->status.framesize;
#if CONFIG_CAMERA_PY260_SLOW_CAPTURE
    // A readback at 5 MHz can succeed while VSYNC stops. Use the startup
    // clock for mode changes only if this driver lowered XCLK after init.
    bool slow = s_state->py260_slow_capture;
    if (slow && xclk_timer_conf(s_saved_config.ledc_timer, s_saved_config.xclk_freq_hz) != ESP_OK) {
        return -1;
    }
#endif
    int ret = esp32_camera_mega_ccm_apply_mode(sensor, size, configure_jpeg);
    // A write can succeed even when its readback times out. Give rollback
    // its own deadline and propagate the original error even if it succeeds.
    bool confirmed = ret == 0 ||
                     esp32_camera_mega_ccm_apply_mode(sensor, previous, configure_jpeg) == 0;
#if CONFIG_CAMERA_PY260_SLOW_CAPTURE
    if (slow) {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (xclk_timer_conf(s_saved_config.ledc_timer, sensor->xclk_freq_hz) != ESP_OK) {
            confirmed = false;
            ret = -1;
        }
    }
#endif
    cam_set_mode_confirmed(confirmed);
    if (!confirmed) {
        ESP_LOGE(TAG, "Cannot confirm sensor mode, capture paused until reconfiguration");
    }
    return ret;
}

static size_t py260_high_quality_min_buffer_size(framesize_t size)
{
    size_t pixels = (size_t)resolution[size].width * resolution[size].height;
    return pixels * 2 / 3;
}

bool esp32_camera_mega_ccm_fits_capture(framesize_t size, int quality)
{
    // A larger mode may require different DMA settings and XCLK.
    if (!s_state || (unsigned)size >= FRAMESIZE_INVALID || quality < 0 || quality > 63 ||
        py260_high_quality_min_buffer_size(size) >
        py260_high_quality_min_buffer_size(s_state->capture_framesize)) {
        return false;
    }

    // A caller can opt into a smaller configured buffer by initializing at high quality.
    return esp32_camera_mega_ccm_quality_mode(quality) != 0 ||
           s_state->py260_high_quality_configured ||
           cam_get_fb_size() >= py260_high_quality_min_buffer_size(size);
}
#endif

#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S31
// LCD_CAM generates XCLK in ll_cam_set_pin()/ll_cam_config(), so there is no
// LEDC channel to start here. It still has to be stopped on deinit: leaving
// the pin on CAM_CLK keeps the sensor streaming and collapses Wi-Fi.
// https://github.com/espressif/esp32-camera/issues/869
#define CAMERA_ENABLE_OUT_CLOCK(v)
#define CAMERA_DISABLE_OUT_CLOCK() camera_disable_out_clock()
#else
#define CAMERA_ENABLE_OUT_CLOCK(v) camera_enable_out_clock((v))
#define CAMERA_DISABLE_OUT_CLOCK() camera_disable_out_clock()
#endif

typedef struct {
    int (*detect)(int slv_addr, sensor_id_t *id);
    int (*init)(sensor_t *sensor);
} sensor_func_t;

static const sensor_func_t g_sensors[] = {
#if CONFIG_OV7725_SUPPORT
    {esp32_camera_ov7725_detect, esp32_camera_ov7725_init},
#endif
#if CONFIG_OV7670_SUPPORT
    {esp32_camera_ov7670_detect, esp32_camera_ov7670_init},
#endif
#if CONFIG_OV2640_SUPPORT
    {esp32_camera_ov2640_detect, esp32_camera_ov2640_init},
#endif
#if CONFIG_OV3640_SUPPORT
    {esp32_camera_ov3640_detect, esp32_camera_ov3640_init},
#endif
#if CONFIG_OV3660_SUPPORT
    {esp32_camera_ov3660_detect, esp32_camera_ov3660_init},
#endif
#if CONFIG_OV5640_SUPPORT
    {esp32_camera_ov5640_detect, esp32_camera_ov5640_init},
#endif
#if CONFIG_NT99141_SUPPORT
    {esp32_camera_nt99141_detect, esp32_camera_nt99141_init},
#endif
#if CONFIG_GC2145_SUPPORT
    {esp32_camera_gc2145_detect, esp32_camera_gc2145_init},
#endif
#if CONFIG_GC032A_SUPPORT
    {esp32_camera_gc032a_detect, esp32_camera_gc032a_init},
#endif
#if CONFIG_GC0308_SUPPORT
    {esp32_camera_gc0308_detect, esp32_camera_gc0308_init},
#endif
#if CONFIG_BF3005_SUPPORT
    {esp32_camera_bf3005_detect, esp32_camera_bf3005_init},
#endif
#if CONFIG_BF20A6_SUPPORT
    {esp32_camera_bf20a6_detect, esp32_camera_bf20a6_init},
#endif
#if CONFIG_SC101IOT_SUPPORT
    {esp32_camera_sc101iot_detect, esp32_camera_sc101iot_init},
#endif
#if CONFIG_SC030IOT_SUPPORT
    {esp32_camera_sc030iot_detect, esp32_camera_sc030iot_init},
#endif
#if CONFIG_SC031GS_SUPPORT
    {esp32_camera_sc031gs_detect, esp32_camera_sc031gs_init},
#endif
#if CONFIG_MEGA_CCM_SUPPORT
    {esp32_camera_mega_ccm_detect, esp32_camera_mega_ccm_init},
#endif
#if CONFIG_HM1055_SUPPORT
    {esp32_camera_hm1055_detect, esp32_camera_hm1055_init},
#endif
#if CONFIG_HM0360_SUPPORT
    {esp32_camera_hm0360_detect, esp32_camera_hm0360_init},
#endif
};

static esp_err_t camera_probe(const camera_config_t *config, camera_model_t *out_camera_model)
{
    esp_err_t ret = ESP_OK;
    *out_camera_model = CAMERA_NONE;
    if (s_state != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_state = (camera_state_t *) calloc(1, sizeof(camera_state_t));
    if (!s_state) {
        return ESP_ERR_NO_MEM;
    }

    if (config->pin_xclk >= 0) {
        ESP_LOGD(TAG, "Enabling XCLK output");
        CAMERA_ENABLE_OUT_CLOCK(config);
    }

    if (config->pin_sccb_sda != -1) {
        ESP_LOGD(TAG, "Initializing SCCB");
        ret = SCCB_Init(config->pin_sccb_sda, config->pin_sccb_scl);
    } else {
        ESP_LOGD(TAG, "Using existing I2C port");
        ret = SCCB_Use_Port(config->sccb_i2c_port);
    }

    if(ret != ESP_OK) {
        ESP_LOGE(TAG, "sccb init err");
        goto err;
    }

    if (config->pin_pwdn >= 0) {
        ESP_LOGD(TAG, "Resetting camera by power down line");
        gpio_config_t conf = { 0 };
        conf.pin_bit_mask = 1LL << config->pin_pwdn;
        conf.mode = GPIO_MODE_OUTPUT;
        gpio_config(&conf);

        // careful, logic is inverted compared to reset pin
        gpio_set_level(config->pin_pwdn, 1);
        vTaskDelay(10 / portTICK_PERIOD_MS);
        gpio_set_level(config->pin_pwdn, 0);
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }

    if (config->pin_reset >= 0) {
        ESP_LOGD(TAG, "Resetting camera");
        gpio_config_t conf = { 0 };
        conf.pin_bit_mask = 1LL << config->pin_reset;
        conf.mode = GPIO_MODE_OUTPUT;
        gpio_config(&conf);

        gpio_set_level(config->pin_reset, 0);
        vTaskDelay(10 / portTICK_PERIOD_MS);
        gpio_set_level(config->pin_reset, 1);
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }

    ESP_LOGD(TAG, "Searching for camera address");
    vTaskDelay(10 / portTICK_PERIOD_MS);

    int camera_model_id;
    uint8_t slv_addr = 0x0;

    /**
     * This loop probes each known sensor until a supported camera is detected
     */
    for(camera_model_id = 0; *out_camera_model == CAMERA_NONE && camera_model_id < CAMERA_MODEL_MAX ; camera_model_id++) {
        slv_addr = camera_sensor[camera_model_id].sccb_addr;

        if (ESP_OK != SCCB_Probe(slv_addr)) {
            continue;
        }

        s_state->sensor.slv_addr = slv_addr;
        s_state->sensor.xclk_freq_hz = config->xclk_freq_hz;

        /**
         * Read sensor ID and then initialize sensor
         * Attention: Some sensors have the same SCCB address. Therefore, several attempts may be made in the detection process
         */
        sensor_id_t *id = &s_state->sensor.id;

        for (size_t i = 0; i < sizeof(g_sensors) / sizeof(sensor_func_t); i++) {
            int detected = g_sensors[i].detect(slv_addr, id);
            if (detected < 0) {
                ret = ESP_FAIL;
                goto err;
            }
            if (detected > 0) {
                ESP_LOGI(TAG, "Camera PID=0x%02x VER=0x%02x MIDL=0x%02x MIDH=0x%02x",
                    id->PID, id->VER, id->MIDH, id->MIDL);
                camera_sensor_info_t *info = esp_camera_sensor_get_info(id);
                if (NULL != info) {
                    *out_camera_model = info->model;
                    ESP_LOGI(TAG, "Detected %s camera", info->name);
                    g_sensors[i].init(&s_state->sensor);
                    break;
                }
            }
        }
    }

    if (CAMERA_NONE == *out_camera_model) { //If no supported sensors are detected
        ESP_LOGE(TAG, "Detected camera not supported.");
        ret = ESP_ERR_NOT_SUPPORTED;
        goto err;
    }

    ESP_LOGI(TAG, "Detected camera at address=0x%02x", slv_addr);

    ESP_LOGD(TAG, "Doing SW reset of sensor");
    vTaskDelay(10 / portTICK_PERIOD_MS);

    return s_state->sensor.reset(&s_state->sensor);
err :
    CAMERA_DISABLE_OUT_CLOCK();
    return ret;
}

static pixformat_t camera_frame_format(pixformat_t sensor_format)
{
#if CONFIG_CAMERA_CONVERTER_ENABLED
    switch (s_saved_config.conv_mode) {
    case YUV422_TO_YUV420:
        return PIXFORMAT_YUV420;
    case CONV_DISABLE:
        break;
    default:
        return PIXFORMAT_RGB565;
    }
#endif
    return sensor_format;
}

esp_err_t esp_camera_init(const camera_config_t *config)
{
    esp_err_t err;
    s_saved_config = *config;
    err = cam_init(config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed with error 0x%x", err);
        return err;
    }

    camera_model_t camera_model = CAMERA_NONE;
    err = camera_probe(config, &camera_model);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera probe failed with error 0x%x(%s)", err, esp_err_to_name(err));
        goto fail;
    }

    framesize_t frame_size = (framesize_t) config->frame_size;
    pixformat_t pix_format = (pixformat_t) config->pixel_format;

    if (PIXFORMAT_JPEG == pix_format && (!camera_sensor[camera_model].support_jpeg)) {
        ESP_LOGE(TAG, "JPEG format is not supported on this sensor");
        err = ESP_ERR_NOT_SUPPORTED;
        goto fail;
    }

    if (frame_size > camera_sensor[camera_model].max_size) {
        ESP_LOGW(TAG, "The frame size exceeds the maximum for this sensor, it will be forced to the maximum possible value");
        frame_size = camera_sensor[camera_model].max_size;
    }

    bool format_first = false;
#if CONFIG_MEGA_CCM_SUPPORT
    // The PY260 has a native 2592x1944 mode but no 2560x1920 mode.
    // Select it before sizing the capture buffers and programming the sensor.
    if (camera_model == CAMERA_MEGA_CCM && frame_size == FRAMESIZE_QSXGA) {
        ESP_LOGI(TAG, "Using native PY260 resolution 2592x1944 for 2560x1920");
        frame_size = FRAMESIZE_5MP;
    }
    format_first = camera_model == CAMERA_MEGA_CCM &&
                   s_state->sensor.id.VER == MEGA_CCM_EARLY_REVISION &&
                   pix_format == PIXFORMAT_JPEG;
#endif

    camera_config_t capture_config = *config;
    size_t min_jpeg_buffer_size = 0;
    size_t py260_jpeg_threshold = 0;
#if CONFIG_IDF_TARGET_ESP32S3 && CONFIG_MEGA_CCM_SUPPORT
    if (format_first && frame_size == FRAMESIZE_5MP && config->fb_location == CAMERA_FB_IN_PSRAM) {
        py260_jpeg_threshold = py260_high_quality_min_buffer_size(frame_size);
    }
#endif
#if CONFIG_MEGA_CCM_SUPPORT && CONFIG_CAMERA_JPEG_MODE_FRAME_SIZE_AUTO
    if (format_first && esp32_camera_mega_ccm_quality_mode(config->jpeg_quality) == 0 && config->jpeg_buffer_size == 0) {
        // The early PY260's highest quality can exceed the generic one-byte-per-five-pixels estimate.
        min_jpeg_buffer_size = py260_high_quality_min_buffer_size(frame_size);
        capture_config.jpeg_buffer_size = min_jpeg_buffer_size;
        if (config->fb_location == CAMERA_FB_IN_PSRAM && config->fb_count > 0) {
            size_t pixels = (size_t)resolution[frame_size].width * resolution[frame_size].height;
            uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
            size_t available = heap_caps_get_free_size(caps);
            size_t largest = heap_caps_get_largest_free_block(caps);
            // Leave room for heap overhead, DMA alignment and other PSRAM allocations.
            size_t per_frame = (available - available / 8) / config->fb_count;
            size_t contiguous = largest - largest / 8;
            if (per_frame > contiguous) {
                per_frame = contiguous;
            }
            if (per_frame < min_jpeg_buffer_size) {
                ESP_LOGE(TAG, "PY260 high JPEG quality requires at least %zu bytes per frame",
                         min_jpeg_buffer_size);
                err = ESP_ERR_NO_MEM;
                goto fail;
            }
            capture_config.jpeg_buffer_size = per_frame < pixels ? per_frame : pixels;
        }
    }
#endif
#if CONFIG_MEGA_CCM_SUPPORT
    if (format_first && esp32_camera_mega_ccm_quality_mode(config->jpeg_quality) == 0) {
        // cam_config uses zero to recognize the large PY260 JPEG path.
        capture_config.jpeg_quality = 0;
    }
#endif
    err = cam_config(&capture_config, frame_size, s_state->sensor.id.PID,
                     min_jpeg_buffer_size, py260_jpeg_threshold);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera config failed with error 0x%x", err);
        goto fail;
    }

    s_state->sensor.status.framesize = frame_size;
    s_state->sensor.pixformat = pix_format;
    s_state->capture_framesize = frame_size;
#if CONFIG_MEGA_CCM_SUPPORT
    s_state->py260_high_quality_configured = format_first &&
        esp32_camera_mega_ccm_quality_mode(config->jpeg_quality) == 0;
#endif

    ESP_LOGD(TAG, "Setting frame size to %dx%d", resolution[frame_size].width, resolution[frame_size].height);
#if CONFIG_MEGA_CCM_SUPPORT
    if (format_first) {
        if (esp32_camera_mega_ccm_configure_early_jpeg(&s_state->sensor, frame_size) != 0) {
            ESP_LOGE(TAG, "Failed to configure early PY260 JPEG mode");
            err = ESP_FAIL;
            goto fail;
        }
    } else
#endif
    {
        if (s_state->sensor.set_framesize(&s_state->sensor, frame_size) != 0) {
            ESP_LOGE(TAG, "Failed to set frame size");
            err = ESP_ERR_CAMERA_FAILED_TO_SET_FRAME_SIZE;
            goto fail;
        }
        s_state->sensor.set_pixformat(&s_state->sensor, pix_format);
    }
    if (s_state->sensor.id.PID == OV2640_PID) {
        s_state->sensor.set_gainceiling(&s_state->sensor, GAINCEILING_2X);
        s_state->sensor.set_bpc(&s_state->sensor, false);
        s_state->sensor.set_wpc(&s_state->sensor, true);
        s_state->sensor.set_lenc(&s_state->sensor, true);
    }

    if (pix_format == PIXFORMAT_JPEG) {
        if (s_state->sensor.set_quality(&s_state->sensor, config->jpeg_quality) != 0 && format_first) {
            ESP_LOGE(TAG, "Failed to set JPEG quality");
            err = ESP_FAIL;
            goto fail;
        }
    }
    s_state->sensor.init_status(&s_state->sensor);

#if CONFIG_CAMERA_PY260_SLOW_CAPTURE
    if (py260_jpeg_threshold && config->xclk_freq_hz == 20000000) {
        // Starting at a low XCLK can leave early PY260 firmware in QVGA.
        // Let the 5 MP mode settle before reducing the DVP transfer rate.
        vTaskDelay(pdMS_TO_TICKS(1000));
        err = xclk_timer_conf(config->ledc_timer, 5000000);
        if (err != ESP_OK) {
            goto fail;
        }
        s_state->sensor.xclk_freq_hz = 5000000;
        s_state->py260_slow_capture = true;
        ESP_LOGI(TAG, "PY260 capture XCLK switched to 5 MHz");
    }
#endif
    cam_start();

    return ESP_OK;

fail:
    esp_camera_deinit();
    return err;
}

esp_err_t esp_camera_deinit()
{
    esp_err_t ret = cam_deinit();
    CAMERA_DISABLE_OUT_CLOCK();
    if (s_state) {
        SCCB_Deinit();

        free(s_state);
        s_state = NULL;
    }

    return ret;
}

#define FB_GET_TIMEOUT (4000 / portTICK_PERIOD_MS)

camera_fb_t *esp_camera_fb_get()
{
    if (s_state == NULL) {
        return NULL;
    }
    return cam_take(FB_GET_TIMEOUT);
}

// Snapshot metadata before publishing the frame, while mode changes are excluded.
void camera_set_frame_properties(camera_fb_t *fb)
{
    fb->width = resolution[s_state->sensor.status.framesize].width;
    fb->height = resolution[s_state->sensor.status.framesize].height;
    fb->format = camera_frame_format(s_state->sensor.pixformat);
}

void esp_camera_fb_return(camera_fb_t *fb)
{
    if (s_state == NULL) {
        return;
    }
    cam_give(fb);
}

sensor_t *esp_camera_sensor_get()
{
    if (s_state == NULL) {
        return NULL;
    }
    return &s_state->sensor;
}

esp_err_t esp_camera_save_to_nvs(const char *key)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) {
        return ESP_ERR_CAMERA_NOT_DETECTED;
    }

#if ESP_IDF_VERSION_MAJOR > 3
    nvs_handle_t handle;
#else
    nvs_handle handle;
#endif
    esp_err_t ret = nvs_open(key, NVS_READWRITE, &handle);
    if (ret != ESP_OK) {
        return ret;
    }

    cam_lock_settings();
    camera_nvs_profile_t profile = {
        .status = s->status,
        .pixformat = camera_frame_format(s->pixformat),
    };
    cam_unlock_settings();
    ret = nvs_set_blob(handle, CAMERA_PROFILE_NVS_KEY, &profile, sizeof(profile));
    if (ret == ESP_OK) {
        ret = nvs_commit(handle);
    }
    nvs_close(handle);
    return ret;
}

static esp_err_t camera_apply_profile(sensor_t *s, camera_nvs_profile_t profile,
                                      pixformat_t target_format, bool legacy, bool pre_v3)
{
    bool format_first = false;
    camera_status_t st = profile.status;
    bool restore_quality = target_format == PIXFORMAT_JPEG;
#if CONFIG_MEGA_CCM_SUPPORT
    bool early_jpeg = s->id.PID == MEGA_CCM_PID && s->id.VER == MEGA_CCM_EARLY_REVISION &&
                      target_format == PIXFORMAT_JPEG;
    if (early_jpeg) {
        // Legacy and v2 could store native modes. Legacy zero can also
        // mean init_status cleared the previously selected quality.
        if (legacy && st.quality == 0) {
            restore_quality = false;
        } else if (pre_v3 && st.quality <= 2) {
            st.quality *= 21;
        }
        int quality = restore_quality ? st.quality : s->status.quality;
        if (!esp32_camera_mega_ccm_fits_capture(st.framesize, quality)) {
            ESP_LOGW(TAG, "Reconfigure the camera before restoring this PY260 JPEG profile");
            return ESP_ERR_INVALID_STATE;
        }
    }
    format_first = early_jpeg;
    if (format_first && esp32_camera_mega_ccm_change_mode(s, st.framesize, true) != 0) {
        ESP_LOGE(TAG, "Failed to restore early PY260 JPEG mode");
        return ESP_FAIL;
    }
#endif
    if (!format_first && s->set_framesize(s, st.framesize) != 0) {
        ESP_LOGE(TAG, "Failed to restore frame size");
        return ESP_ERR_CAMERA_FAILED_TO_SET_FRAME_SIZE;
    }
    if (restore_quality && s->set_quality(s, st.quality) != 0) {
        ESP_LOGE(TAG, "Failed to restore JPEG quality");
        return ESP_FAIL;
    }
    // Unsupported controls are expected. A failed supported control leaves
    // a partially applied profile and must be visible to the caller.
#define RESTORE_CONTROL(control, field) do { \
        int result = s->set_##control(s, st.field); \
        if (result != 0 && result != SENSOR_ERR_UNSUPPORTED) { \
            ESP_LOGE(TAG, "Failed to restore " #control " (%d)", result); \
            return ESP_FAIL; \
        } \
    } while (0)
    RESTORE_CONTROL(ae_level, ae_level);
    RESTORE_CONTROL(aec2, aec2);
    RESTORE_CONTROL(aec_value, aec_value);
    RESTORE_CONTROL(agc_gain, agc_gain);
    RESTORE_CONTROL(awb_gain, awb_gain);
    RESTORE_CONTROL(bpc, bpc);
    RESTORE_CONTROL(brightness, brightness);
    RESTORE_CONTROL(colorbar, colorbar);
    RESTORE_CONTROL(contrast, contrast);
    RESTORE_CONTROL(dcw, dcw);
    RESTORE_CONTROL(denoise, denoise);
    RESTORE_CONTROL(exposure_ctrl, aec);
    RESTORE_CONTROL(gain_ctrl, agc);
    RESTORE_CONTROL(gainceiling, gainceiling);
    RESTORE_CONTROL(hmirror, hmirror);
    RESTORE_CONTROL(lenc, lenc);
    RESTORE_CONTROL(raw_gma, raw_gma);
    RESTORE_CONTROL(saturation, saturation);
    RESTORE_CONTROL(sharpness, sharpness);
    RESTORE_CONTROL(special_effect, special_effect);
    RESTORE_CONTROL(vflip, vflip);
    RESTORE_CONTROL(wb_mode, wb_mode);
    RESTORE_CONTROL(whitebal, awb);
    RESTORE_CONTROL(wpc, wpc);
#undef RESTORE_CONTROL
    if (!format_first && s->set_pixformat(s, target_format) != 0) {
        ESP_LOGE(TAG, "Failed to restore pixel format");
        return ESP_ERR_CAMERA_FAILED_TO_SET_OUT_FORMAT;
    }
    return ESP_OK;
}

esp_err_t esp_camera_load_from_nvs(const char *key)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) {
        return ESP_ERR_CAMERA_NOT_DETECTED;
    }

#if ESP_IDF_VERSION_MAJOR > 3
    nvs_handle_t handle;
#else
    nvs_handle handle;
#endif
    esp_err_t ret = nvs_open(key, NVS_READWRITE, &handle);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Error (%d) opening nvs key \"%s\"", ret, key);
        return ret;
    }

    camera_nvs_profile_t profile;
    size_t size = sizeof(profile);
    ret = nvs_get_blob(handle, CAMERA_PROFILE_NVS_KEY, &profile, &size);
    bool pre_v3 = ret == ESP_ERR_NVS_NOT_FOUND;
    if (pre_v3) {
        size = sizeof(profile);
        ret = nvs_get_blob(handle, "profile_v2", &profile, &size);
    }
    bool legacy = ret == ESP_ERR_NVS_NOT_FOUND;
    if (legacy) {
        size = sizeof(profile.status);
        ret = nvs_get_blob(handle, CAMERA_SENSOR_NVS_KEY, &profile.status, &size);
        if (ret == ESP_OK && size != sizeof(profile.status)) {
            ret = ESP_ERR_NVS_INVALID_LENGTH;
        }
        if (ret == ESP_OK) {
            ret = nvs_get_u8(handle, CAMERA_PIXFORMAT_NVS_KEY, &profile.pixformat);
        }
    } else if (ret == ESP_OK && size != sizeof(profile)) {
        ret = ESP_ERR_NVS_INVALID_LENGTH;
    }
    nvs_close(handle);
    if (ret != ESP_OK) {
        return ret;
    }

    pixformat_t capture_format = s_saved_config.pixel_format;
    // Existing profiles store the frame output format, including any conversion.
    // The sensor must continue to produce the configured input for the capture pipeline.
    if (profile.pixformat != camera_frame_format(capture_format)) {
        ESP_LOGW(TAG, "Reconfigure the camera before restoring a profile with a different pixel format");
        return ESP_ERR_INVALID_STATE;
    }

    // Some sensor setters index resolution[] immediately. Validate even
    // correctly sized blobs before pausing capture or touching the sensor.
    framesize_t size_id = profile.status.framesize;
    const camera_sensor_info_t *info = esp_camera_sensor_get_info(&s->id);
    if (!info || (unsigned)size_id >= FRAMESIZE_INVALID || size_id > info->max_size ||
        (capture_format == PIXFORMAT_JPEG && profile.status.quality > 63)) {
        return ESP_ERR_INVALID_ARG;
    }
#if CONFIG_MEGA_CCM_SUPPORT
    if (s->id.PID == MEGA_CCM_PID && !esp32_camera_mega_ccm_supports_size(size_id)) {
        return ESP_ERR_INVALID_ARG;
    }
#endif
    // Raw DMA uses fixed geometry. JPEG can reuse the configured capacity
    // for a smaller image, subject to the PY260 quality check above.
    framesize_t configured = s_state->capture_framesize;
    if ((capture_format != PIXFORMAT_JPEG && size_id != configured) ||
        (size_t)resolution[size_id].width * resolution[size_id].height >
        (size_t)resolution[configured].width * resolution[configured].height) {
        return ESP_ERR_INVALID_STATE;
    }

    cam_begin_mode_change();
    ret = camera_apply_profile(s, profile, capture_format, legacy, pre_v3);
    cam_end_mode_change();
    return ret;
}

void esp_camera_return_all(void) {
    if (s_state == NULL) {
        return;
    }
    cam_give_all();
}

bool esp_camera_available_frames(void)
{
    if (s_state == NULL) {
        return false;
    }
    return cam_get_available_frames();
}

esp_err_t esp_camera_reconfigure(const camera_config_t *config)
{
    if (!config) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_state) {
        esp_err_t err = esp_camera_deinit();
        if (err != ESP_OK) {
            return err;
        }
    }
    s_saved_config = *config;
    return esp_camera_init(&s_saved_config);
}

esp_err_t esp_camera_set_psram_mode(bool enable)
{
    cam_set_psram_mode(enable);
    if (!s_state) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_camera_reconfigure(&s_saved_config);
}

bool esp_camera_get_psram_mode(void)
{
    return cam_get_psram_mode();
}
