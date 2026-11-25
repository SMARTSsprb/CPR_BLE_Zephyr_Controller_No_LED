/**
 * @file    aed_sensor.h
 * @brief   49E Linear Hall Effect Sensor Driver for AED Pad Placement (Zephyr RTOS)
 *          Two pads are watched together: padChest (= left, ADC ch0) and padHip (= right, ADC ch1).
 * @version 10.0.0
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "cpr_config.h"

#ifdef __cplusplus
extern "C" {
#endif

int aed_sensor_init(void);

/**
 * @brief  Pad listener on / off (commands A1 / A0).
 *         On: calibrates both baselines (pads must be detached), then both
 *         pads are watched for attachment.
 */
void aed_sensor_set_active(bool active);

bool aed_sensor_is_active(void);

/**
 * @brief  Read both pads once (debounced, with hysteresis).
 * @param  chest  out: true = chest pad attached
 * @param  hip    out: true = hip pad attached
 */
void aed_sensor_poll(bool *chest, bool *hip);

#ifdef __cplusplus
}
#endif
