/**
 * @file    aed_sensor.c
 * @brief   49E Linear Hall Effect Sensor Driver Implementation (Zephyr RTOS)
 *          Chest pad (= left) on ADC1_CH0 (GPIO 0), Hip pad (= right) on ADC1_CH1 (GPIO 1).
 *          Both pads are watched at the same time while the listener is active.
 *          16-sample oversampling + hysteresis + 2-sample confirm for thin/small magnets.
 * @version 10.0.0
 */

#include "aed_sensor.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/logging/log.h>
#include <stdlib.h>

LOG_MODULE_REGISTER(aed_sensor, LOG_LEVEL_INF);

struct pad {
    uint8_t channel;
    const char *name;
    int16_t baseline;
    bool    attached;
    uint8_t confirm;
};

static const struct device *adc_dev = NULL;
static volatile bool s_active = false;

static struct pad s_chest = { .channel = AED_ADC_CH_CHEST, .name = "CHEST" };
static struct pad s_hip   = { .channel = AED_ADC_CH_HIP,   .name = "HIP"   };

static int adc_read_channel(uint8_t channel, int16_t *out_val)
{
    if (!adc_dev || !device_is_ready(adc_dev)) {
        *out_val = 2048; /* Dummy midpoint if ADC not ready */
        return -ENODEV;
    }

    struct adc_channel_cfg ch_cfg = {
        .gain = ADC_GAIN_1_4,
        .reference = ADC_REF_INTERNAL,
        .acquisition_time = ADC_ACQ_TIME_DEFAULT,
        .channel_id = channel,
    };

    adc_channel_setup(adc_dev, &ch_cfg);

    int16_t sample = 0;
    struct adc_sequence sequence = {
        .channels = BIT(channel),
        .buffer = &sample,
        .buffer_size = sizeof(sample),
        .resolution = AED_ADC_RESOLUTION_BITS,
    };

    int ret = adc_read(adc_dev, &sequence);
    if (ret == 0) {
        *out_val = sample;
    }
    return ret;
}

static int16_t read_hall_average(uint8_t channel, uint8_t samples)
{
    int32_t sum = 0;
    int16_t val = 0;
    for (uint8_t i = 0; i < samples; ++i) {
        adc_read_channel(channel, &val);
        sum += val;
        k_busy_wait(200);
    }
    return (int16_t)(sum / samples);
}

static void pad_reset(struct pad *p)
{
    p->attached = false;
    p->confirm  = 0;
}

static void pad_calibrate(struct pad *p)
{
    p->baseline = read_hall_average(p->channel, AED_CALIBRATION_SAMPLES);
    pad_reset(p);
    LOG_INF("%s pad calibrated (ch %u): baseline=%d (threshold=%d, hysteresis=%d)",
            p->name, p->channel, p->baseline, AED_DIFF_THRESHOLD, AED_HYSTERESIS_THRESHOLD);
}

static bool pad_update(struct pad *p)
{
    int16_t current = read_hall_average(p->channel, AED_OVERSAMPLE_COUNT);
    int16_t diff = (int16_t)abs(current - p->baseline);

    if (!p->attached) {
        if (diff >= AED_DIFF_THRESHOLD) {
            if (++p->confirm >= 2) {
                p->attached = true;
                p->confirm  = 0;
                LOG_INF("%s pad ATTACHED (ADC=%d, baseline=%d, diff=%d)", p->name, current, p->baseline, diff);
            }
        } else {
            p->confirm = 0;
        }
    } else {
        if (diff <= AED_HYSTERESIS_THRESHOLD) {
            if (++p->confirm >= 2) {
                p->attached = false;
                p->confirm  = 0;
                LOG_INF("%s pad DETACHED (ADC=%d, baseline=%d, diff=%d)", p->name, current, p->baseline, diff);
            }
        } else {
            p->confirm = 0;
        }
    }
    return p->attached;
}

int aed_sensor_init(void)
{
    adc_dev = DEVICE_DT_GET(DT_NODELABEL(adc0));
    if (!device_is_ready(adc_dev)) {
        LOG_WRN("ADC0 device not ready");
    } else {
        LOG_INF("ADC0 initialized for dual 49E Hall sensors (Chest=GPIO0/CH0, Hip=GPIO1/CH1)");
    }

    s_active = false;
    pad_reset(&s_chest);
    pad_reset(&s_hip);
    return 0;
}

void aed_sensor_set_active(bool active)
{
    if (active) {
        s_active = false;              /* poll loop idles while calibrating */
        pad_calibrate(&s_chest);
        pad_calibrate(&s_hip);
        s_active = true;
        LOG_INF(">>> AED pad listener ON (both pads, Cmd 'A1')");
    } else {
        s_active = false;
        pad_reset(&s_chest);
        pad_reset(&s_hip);
        LOG_INF("<<< AED pad listener OFF (Cmd 'A0')");
    }
}

bool aed_sensor_is_active(void)
{
    return s_active;
}

void aed_sensor_poll(bool *chest, bool *hip)
{
    if (!s_active) {
        *chest = false;
        *hip   = false;
        return;
    }
    *chest = pad_update(&s_chest);
    *hip   = pad_update(&s_hip);
}
