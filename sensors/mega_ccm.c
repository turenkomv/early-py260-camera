// Copyright 2015-2021 Espressif Systems (Shanghai) PTE LTD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at

//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "sccb.h"
#include "cam_hal.h"
#include "mega_ccm.h"
#include "mega_ccm_regs.h"
#include "mega_ccm_settings.h"

#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_ARDUHAL_ESP_LOG)
#include "esp32-hal-log.h"
#else
#include "esp_log.h"
static const char *TAG = "mega_ccm";
#endif

#define H8(v) ((v)>>8)
#define L8(v) ((v)&0xff)
#define PY260_SCCB_TIMEOUT_MS 100
#define PY260_MODE_TIMEOUT_MS 2500
#define PY260_MODE_POLL_MS 100
#define PY260_JPEG_SETTLE_MS 500

static int write_reg(uint8_t slv_addr, const uint16_t reg, uint8_t value){
    int ret = 0;
    ret = SCCB_Write16(slv_addr, reg, value);
    return ret;
}

static int read_revision(uint8_t slv_addr)
{
    for (int attempt = 0; attempt < 3; ++attempt) {
        int revision = SCCB_Read16_With_Status(slv_addr, SYSTEM_CLK_DIV_REG, PY260_SCCB_TIMEOUT_MS);
        if (revision >= 0) {
            return revision;
        }
        if (attempt < 2) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    ESP_LOGE(TAG, "Could not read the PY260 revision");
    return -1;
}

static int mode_time_left_ms(int64_t deadline)
{
    int64_t remaining = deadline - esp_timer_get_time();
    return remaining > 0 ? remaining / 1000 : 0;
}

static int write_verified(uint8_t slv_addr, uint16_t reg, uint8_t value, int64_t deadline)
{
    int bus_errors = 0;
    bool retry_read = false;
    for (int attempt = 0; attempt < 20 && bus_errors < 3; ++attempt) {
        int remaining = mode_time_left_ms(deadline);
        if (remaining <= PY260_MODE_POLL_MS) {
            break;
        }
        if (!retry_read && SCCB_Write16_With_Timeout(slv_addr, reg, value, PY260_SCCB_TIMEOUT_MS) != 0) {
            ++bus_errors;
        } else {
            // A failed readback does not mean that the write failed. Avoid
            // restarting the sensor's mode transition on every read error.
            if (mode_time_left_ms(deadline) <= PY260_MODE_POLL_MS) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(PY260_MODE_POLL_MS));
            remaining = mode_time_left_ms(deadline);
            if (remaining == 0) {
                break;
            }
            int timeout = remaining < PY260_SCCB_TIMEOUT_MS ? remaining : PY260_SCCB_TIMEOUT_MS;
            int actual = SCCB_Read16_With_Status(slv_addr, reg, timeout);
            if (actual == value) {
                return 0;
            }
            retry_read = actual < 0;
            bus_errors = actual < 0 ? bus_errors + 1 : 0;
        }
    }
    ESP_LOGE(TAG, "Sensor did not apply register 0x%04x = 0x%02x", reg, value);
    return -1;
}

static int reset(sensor_t *sensor)
{
    int ret;
    if (sensor->id.VER == MEGA_CCM_EARLY_REVISION) {
        ret = SCCB_Write16_With_Timeout(sensor->slv_addr, CAMERA_RST_REG, 0x00, PY260_SCCB_TIMEOUT_MS);
        if (ret != 0) {
            return ret;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        ret = SCCB_Write16_With_Timeout(sensor->slv_addr, CAMERA_RST_REG, 0x01, PY260_SCCB_TIMEOUT_MS);
    } else {
        ret = write_reg(sensor->slv_addr, CAMERA_RST_REG, 0x00);
        ret += write_reg(sensor->slv_addr, CAMERA_RST_REG, 0x01);
    }
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    return ret;
}

static int set_pixformat_until(sensor_t *sensor, pixformat_t pixformat, int64_t deadline)
{
    int ret = 0;
    switch (pixformat) {
    case PIXFORMAT_JPEG:
        if (sensor->id.VER == MEGA_CCM_EARLY_REVISION) {
            // JPEG output must settle before the early firmware accepts a resolution.
            ret = write_verified(sensor->slv_addr, PIXEL_FMT_REG, 0x01,
                                 deadline - PY260_JPEG_SETTLE_MS * 1000);
            if (ret == 0) {
                vTaskDelay(pdMS_TO_TICKS(PY260_JPEG_SETTLE_MS));
            }
        } else {
            ret = write_reg(sensor->slv_addr, PIXEL_FMT_REG, 0x01);
        }
        break;
    case PIXFORMAT_RGB565:
        ret = write_reg(sensor->slv_addr, PIXEL_FMT_REG, 0x02);
        break;
    case PIXFORMAT_YUV422:
        ret = write_reg(sensor->slv_addr, PIXEL_FMT_REG, 0x03);
        break;
    default:
        ESP_LOGW(TAG, "unsupported format");
        ret = -1;
        break;
    }
    if (ret == 0) {
        sensor->pixformat = pixformat;
        ESP_LOGD(TAG, "Set pixformat to: %u", pixformat);
    }

    return ret;
}

static int set_pixformat(sensor_t *sensor, pixformat_t pixformat)
{
    cam_begin_mode_change();
    int ret = set_pixformat_until(sensor, pixformat, esp_timer_get_time() + PY260_MODE_TIMEOUT_MS * 1000);
    cam_end_mode_change();
    return ret;
}

static const uint8_t modes[] = {
    [FRAMESIZE_QVGA] = 0x01,
    [FRAMESIZE_VGA] = 0x02,
    [FRAMESIZE_HD] = 0x03,
    [FRAMESIZE_UXGA] = 0x04,
    [FRAMESIZE_FHD] = 0x05,
    [FRAMESIZE_5MP] = 0x06,
    [FRAMESIZE_96X96] = 0x07,
    [FRAMESIZE_128X128] = 0x08,
    [FRAMESIZE_320X320] = 0x09,
};

bool esp32_camera_mega_ccm_supports_size(framesize_t framesize)
{
    return (unsigned)framesize < sizeof(modes) && modes[framesize] != 0;
}

static int set_framesize_until(sensor_t *sensor, framesize_t framesize, int64_t deadline)
{
    if (!esp32_camera_mega_ccm_supports_size(framesize)) {
        ESP_LOGW(TAG, "unsupported framesize");
        return -1;
    }
    uint16_t w = resolution[framesize].width;
    uint16_t h = resolution[framesize].height;
    uint8_t mode = modes[framesize];
    int ret;
    if (sensor->id.VER == MEGA_CCM_EARLY_REVISION && sensor->pixformat == PIXFORMAT_JPEG) {
        // Keep the early sensor's clock configuration when changing JPEG modes.
        ret = write_verified(sensor->slv_addr, RESOLUTION_REG, mode, deadline);
    } else {
        ret = write_reg(sensor->slv_addr, RESOLUTION_REG, mode);
        if (mode <= 0x05) {
            ret += write_reg(sensor->slv_addr, SYSTEM_CLK_DIV_REG, 0x02);
            ret += write_reg(sensor->slv_addr, SYSTEM_PLL_DIV_REG, 0x01);
        }
    }
    if (ret == 0) {
        sensor->status.framesize = framesize;
        ESP_LOGD(TAG, "Set framesize to: %ux%u", w, h);
    }
    return ret;
}

static int set_framesize(sensor_t *sensor, framesize_t framesize)
{
    if (!esp32_camera_mega_ccm_supports_size(framesize)) {
        return -1;
    }
    cam_begin_mode_change();
    int ret = -1;
    if (sensor->id.VER == MEGA_CCM_EARLY_REVISION && sensor->pixformat == PIXFORMAT_JPEG &&
        !esp32_camera_mega_ccm_fits_capture(framesize, sensor->status.quality)) {
        ESP_LOGW(TAG, "Reconfigure the camera before changing PY260 frame size");
    } else {
        ret = esp32_camera_mega_ccm_change_mode(sensor, framesize, false);
    }
    cam_end_mode_change();
    return ret;
}

int esp32_camera_mega_ccm_configure_early_jpeg(sensor_t *sensor, framesize_t framesize)
{
    // Both register sequences, including the settling delay, share the same deadline.
    int64_t deadline = esp_timer_get_time() + PY260_MODE_TIMEOUT_MS * 1000;
    int ret = set_pixformat_until(sensor, PIXFORMAT_JPEG, deadline);
    return ret == 0 ? set_framesize_until(sensor, framesize, deadline) : ret;
}

int esp32_camera_mega_ccm_apply_mode(sensor_t *sensor, framesize_t size, bool configure_jpeg)
{
    if (configure_jpeg) {
        return esp32_camera_mega_ccm_configure_early_jpeg(sensor, size);
    }
    return set_framesize_until(sensor, size, esp_timer_get_time() + PY260_MODE_TIMEOUT_MS * 1000);
}

static int set_hmirror(sensor_t *sensor, int enable)
{
    int ret = 0;
    ret = write_reg(sensor->slv_addr, IMAGE_MIRROR_REG, enable);
    if (ret == 0) {
        sensor->status.hmirror = enable;
        ESP_LOGD(TAG, "Set h-mirror to: %d", enable);
    }
    return ret;
}

static int set_vflip(sensor_t *sensor, int enable)
{
    int ret = 0;
    ret = write_reg(sensor->slv_addr, IMAGE_FLIP_REG, enable);
    if (ret == 0) {
        sensor->status.vflip = enable;
        ESP_LOGD(TAG, "Set v-flip to: %d", enable);
    }
    return ret;
}
static int set_quality(sensor_t *sensor, int qs)
{
    cam_begin_mode_change();
    const int requested_quality = qs;
    bool early_jpeg = sensor->id.VER == MEGA_CCM_EARLY_REVISION && sensor->pixformat == PIXFORMAT_JPEG;
    if (early_jpeg) {
        if (!esp32_camera_mega_ccm_fits_capture(sensor->status.framesize, qs)) {
            ESP_LOGW(TAG, "Invalid or incompatible PY260 JPEG quality");
            cam_end_mode_change();
            return -1;
        }
        qs = esp32_camera_mega_ccm_quality_mode(qs);
    }
    int ret = early_jpeg
        ? SCCB_Write16_With_Timeout(sensor->slv_addr, IMAGE_QUALITY_REG, qs, PY260_SCCB_TIMEOUT_MS)
        : write_reg(sensor->slv_addr, IMAGE_QUALITY_REG, qs);
    if (early_jpeg) {
        cam_set_quality_confirmed(ret == 0);
    }
    if (ret == 0) {
        sensor->status.quality = requested_quality;
        ESP_LOGD(TAG, "Set quality to: %d", qs);
    }
    cam_end_mode_change();
    return ret;
}


static int set_brightness(sensor_t *sensor, int level)
{
    int ret = 0;
    if(level < 0) {
        level = 0;
    } else if(level > 8) {
        level = 8;
    }
    ret = write_reg(sensor->slv_addr, BRIGHTNESS_REG, level);
    if (ret == 0) {
        ESP_LOGD(TAG, "Set brightness to: %d", level);
        sensor->status.brightness = level;
    }
    return ret;
}

static int set_contrast (sensor_t *sensor, int level)
{
     int ret = 0;
    if(level < 0) {
        level = 0;
    } else if(level > 6) {
        level = 6;
    }
    ret = write_reg(sensor->slv_addr, CONTRAST_REG, level);
    if (ret == 0) {
        ESP_LOGD(TAG, "Set contrast to: %d", level);
        sensor->status.contrast = level;
    }
    return ret;
}

static int set_saturation (sensor_t *sensor, int level)
{
     int ret = 0;
    if(level < 0) {
        level = 0;
    } else if(level > 6) {
        level = 6;
    }
    ret = write_reg(sensor->slv_addr, SATURATION_REG, level);
    if (ret == 0) {
        ESP_LOGD(TAG, "Set saturation to: %d", level);
        sensor->status.saturation = level;
    }
    return ret;
}
static int set_agc_mode (sensor_t *sensor, int enable)
{
    int ret = 0;
    ret = write_reg(sensor->slv_addr, AGC_MODE_REG, enable);
    if (ret == 0) {
        ESP_LOGD(TAG, "Set agc mode to: %d", enable);
        sensor->status.aec2 = enable;
    }
    return ret;
}


static int set_wb_mode (sensor_t *sensor, int mode)
{
  int ret = 0;
    if(mode < 0) {
        mode = 0;
    } else if(mode > 5) {
        mode = 5;
    }
    ret = write_reg(sensor->slv_addr, AWB_MODE_REG, mode);
    if (ret == 0) {
        ESP_LOGD(TAG, "Set wb_mode to: %d", mode);
        sensor->status.wb_mode = mode;
    }
    return ret;

}

static int set_special_effect (sensor_t *sensor, int effect)
{

     int ret = 0;
    if(effect < 0) {
        effect = 0;
    } else if(effect > 6) {
        effect = 6;
    }
    ret = write_reg(sensor->slv_addr, SPECIAL_REG, effect);
    if (ret == 0) {
        ESP_LOGD(TAG, "Set special_effect to: %d", effect);
        sensor->status.special_effect = effect;
    }
    return ret;

}


static int analog_gain (sensor_t *sensor, int val)
{

     int ret = 0;
    ret = write_reg(sensor->slv_addr, MANUAL_AGC_REG, val);
    if (ret == 0) {
        sensor->status.agc_gain = val;
        ESP_LOGD(TAG, "Set analog gain to: %d", val);
    }
    return ret;

}


static int exposure_line (sensor_t *sensor, int val)
{

     int ret = 0;
    ret = write_reg(sensor->slv_addr, MANUAL_EXP_H_REG, val>>8);
    if (ret != 0) {
        return ret;
    }
    ret = write_reg(sensor->slv_addr, MANUAL_EXP_L_REG, val & 0xff);
    if (ret == 0) {
        sensor->status.aec_value = val;
        ESP_LOGD(TAG, "Set exposure_line to: %d", val);
    }
    return ret;

}


static int init_status(sensor_t *sensor)
{
    sensor->status.brightness = 0;
    sensor->status.contrast = 0;
    sensor->status.saturation = 0;
    sensor->status.sharpness = 0;
    sensor->status.denoise = 0;
    sensor->status.ae_level = 0;
    sensor->status.gainceiling = 0;
    sensor->status.awb = 0;
    sensor->status.dcw = 0;
    sensor->status.agc = 0;
    sensor->status.aec = 0;
    sensor->status.hmirror = 0;
    sensor->status.vflip = 0;
    sensor->status.colorbar = 0;
    sensor->status.bpc = 0;
    sensor->status.wpc = 0;
    sensor->status.raw_gma = 0;
    sensor->status.lenc = 0;
    sensor->status.special_effect = 0;
    sensor->status.wb_mode = 0;
    sensor->status.awb_gain = 0;
    sensor->status.agc_gain = 0;
    sensor->status.aec_value = 0;
    sensor->status.aec2 = 0;
    return 0;
}

static int set_dummy(sensor_t *sensor, int val)
{
    ESP_LOGW(TAG, "Unsupported");
    return SENSOR_ERR_UNSUPPORTED;
}
static int set_gainceiling_dummy(sensor_t *sensor, gainceiling_t val)
{
    ESP_LOGW(TAG, "Unsupported");
    return SENSOR_ERR_UNSUPPORTED;
}

int esp32_camera_mega_ccm_detect(int slv_addr, sensor_id_t *id)
{
    if (MEGA_CCM_SCCB_ADDR == slv_addr) {
        int h = SCCB_Read16_With_Status(slv_addr, SENSOR_ID_HIGH, PY260_SCCB_TIMEOUT_MS);
        int l = SCCB_Read16_With_Status(slv_addr, SENSOR_ID_LOW, PY260_SCCB_TIMEOUT_MS);
        if (h < 0 || l < 0) {
            return 0;
        }
        uint16_t PID = (h<<8) | l;
        if (MEGA_CCM_PID == PID) {
            int revision = read_revision(slv_addr);
            if (revision < 0) {
                return revision;
            }
            id->PID = PID;
            id->VER = revision;
            return PID;
        } else {
            ESP_LOGI(TAG, "Mismatch PID=0x%x", PID);
        }
    }
    return 0;
}

int esp32_camera_mega_ccm_init(sensor_t *sensor)
{
    sensor->init_status = init_status;
    sensor->reset = reset;
    sensor->set_pixformat = set_pixformat;
    sensor->set_framesize = set_framesize;
    sensor->set_contrast = set_contrast;
    sensor->set_brightness = set_brightness;
    sensor->set_saturation = set_saturation;
    sensor->set_sharpness = set_dummy;
    sensor->set_denoise = set_dummy;
    sensor->set_gainceiling = set_gainceiling_dummy;
    sensor->set_quality = set_quality;
    sensor->set_colorbar = set_dummy;
    sensor->set_whitebal = set_dummy;
    sensor->set_gain_ctrl = set_dummy;
    sensor->set_exposure_ctrl = set_dummy;
    sensor->set_hmirror = set_hmirror;
    sensor->set_vflip = set_vflip;

    sensor->set_aec2 = set_agc_mode;
    sensor->set_awb_gain = set_dummy;
    sensor->set_agc_gain = analog_gain;
    sensor->set_aec_value = exposure_line;

    sensor->set_special_effect = set_special_effect;
    sensor->set_wb_mode = set_wb_mode;
    sensor->set_ae_level = set_dummy;

    sensor->set_dcw = set_dummy;
    sensor->set_bpc = set_dummy;
    sensor->set_wpc = set_dummy;

    sensor->set_raw_gma = set_dummy;
    sensor->set_lenc = set_dummy;

    sensor->get_reg = NULL;
    sensor->set_reg = NULL;
    sensor->set_res_raw = NULL;
    sensor->set_pll = NULL;
    sensor->set_xclk = NULL;

    // No autofocus support
    sensor->af_is_supported = NULL;
    sensor->af_init = NULL;
    sensor->af_set_mode = NULL;
    sensor->af_trigger = NULL;
    sensor->af_get_status = NULL;
    sensor->af_set_manual_position = NULL;

    ESP_LOGD(TAG, "MEGA_CCM Attached");
    return 0;
}
