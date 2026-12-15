/*
 *
 * MEGA_CCM driver.
 *
 */
#ifndef __MEGA_CCM_H__
#define __MEGA_CCM_H__

#include "sensor.h"

/* Early PY260 firmware reads the system clock divider register as 0xff. */
#define MEGA_CCM_EARLY_REVISION 0xff

/* Map the common 0..63 JPEG scale onto the three early PY260 modes. */
static inline int esp32_camera_mega_ccm_quality_mode(int quality)
{
    return quality <= 20 ? 0 : quality <= 41 ? 1 : 2;
}

bool esp32_camera_mega_ccm_supports_size(framesize_t framesize);
int esp32_camera_mega_ccm_apply_mode(sensor_t *sensor, framesize_t size, bool configure_jpeg);
// Runtime-only wrapper. Caller must hold a cam_begin_mode_change() scope.
int esp32_camera_mega_ccm_change_mode(sensor_t *sensor, framesize_t size, bool configure_jpeg);
bool esp32_camera_mega_ccm_fits_capture(framesize_t size, int quality);
int esp32_camera_mega_ccm_configure_early_jpeg(sensor_t *sensor, framesize_t size);

/**
 * @brief Detect sensor pid
 *
 * @param slv_addr SCCB address
 * @param id Detection result
 * @return
 *     0:        Sensor ID did not match or could not be read
 *     Positive: Sensor ID and revision were read successfully
 *     Negative: Sensor ID matched but its revision could not be read
 */
int esp32_camera_mega_ccm_detect(int slv_addr, sensor_id_t *id);

/**
 * @brief initialize sensor function pointers
 *
 * @param sensor pointer of sensor
 * @return
 *      Always 0
 */
int esp32_camera_mega_ccm_init(sensor_t *sensor);

#endif // __MEGA_CCM_H__
