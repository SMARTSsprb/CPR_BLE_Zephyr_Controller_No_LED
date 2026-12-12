/**
 * @file    main.c
 * @brief   CPR Training Monitor - Main Application Entry Point (Zephyr RTOS, No LED)
 * @version 10.0.0
 *
 * The mobile App is the BLE central and connects directly to the Manikin
 * (the AED is a separate device, also connected to the App).
 *
 * Events sent to the App (15 byte CprPacket, only when a value changes):
 *   PTYPE_COMPRESSION 0x02  -1 recoil failed, 0 idle, 1 shallow, 2 good
 *   PTYPE_AIR         0x05  breath 1 (held 0.5 s) then 0
 *   PTYPE_HEART       0x06  heart mode 0 off, 1 normal pulse
 *   PTYPE_PAD_CHEST   0x07  chest pad (= left)  0 detached, 1 attached
 *   PTYPE_PAD_HIP     0x08  hip pad (= right)   0 detached, 1 attached
 *   PTYPE_OTA         0x0B  ota mode 1 entering OTA loader
 *
 * Commands from the App (NUS RX):
 *   C or ?   announce      A0 / A1   pad listener off / on (both pads)
 *   B0 / B1  breath off/on H0 / H1   heart stopped / normal 72 bpm
 *   O1       enter OTA mode (notifies PTYPE_OTA=1, sets boot flag, reboots)
 *
 * When the App enables notify, the current values are sent once (snapshot).
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/bluetooth/bluetooth.h>
#ifdef CONFIG_RETENTION_BOOT_MODE
#include <zephyr/retention/bootmode.h>
#endif

#include "cpr_config.h"
#include "cpr_protocol.h"
#include "ble_service.h"
#include "ir_sensor.h"
#include "haptic.h"
#include "aed_sensor.h"
#include "air_sensor.h"
#include "battery.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/* Thread Stack Sizes & Priorities */
#define STACK_SIZE_SENSOR   2048
#define STACK_SIZE_HEART    1024
#define STACK_SIZE_AED      1536
#define STACK_SIZE_AIR      2048

#define PRIORITY_SENSOR     2   /* High priority for deterministic 1 kHz optical sampling */
#define PRIORITY_HEART      5   /* Background rhythmic haptic driver */
#define PRIORITY_AED        6   /* 10 Hz pad polling */
#define PRIORITY_AIR        6   /* 50 Hz pressure polling */

#define BREATH_PULSE_MS     500 /* breath event: 1 for 0.5 s, then 0 */

static uint8_t  s_device_id[3] = {0x82, 0x30, 0x9A}; /* Derived from BT MAC */
static atomic_t s_packet_counter;

/* Current values (for snapshot and change detection) */
static volatile bool s_heart_on   = false;
static volatile bool s_last_chest = false;
static volatile bool s_last_hip   = false;

/* =============================================================================
 * EVENT SENDING
 * ============================================================================= */
static void send_event(uint8_t type, int8_t value)
{
    if (!ble_service_is_connected()) {
        return;
    }
    CprPacket p = cpr_protocol_build_packet(type, value,
                    (uint16_t)atomic_inc(&s_packet_counter), s_device_id);
    ble_service_send_packet(&p);
}

/* =============================================================================
 * COMMAND HANDLING
 * BLE callbacks run in the BLE thread: they only store the request and submit
 * a work item. The work item (system work queue) does the slow work
 * (calibration, motor, notify).
 * ============================================================================= */
enum { F_HEART, F_PAD, F_AIR, F_ANNOUNCE, F_SNAPSHOT, F_OTA };

static atomic_t s_flags;
static volatile bool s_req_heart = false;
static volatile bool s_req_pad   = false;
static volatile bool s_req_air   = false;
static struct k_work s_cmd_work;

static void on_ble_heart_cmd(bool normal)
{
    s_req_heart = normal;
    atomic_set_bit(&s_flags, F_HEART);
    k_work_submit(&s_cmd_work);
}

static void on_ble_announce_cmd(void)
{
    atomic_set_bit(&s_flags, F_ANNOUNCE);
    k_work_submit(&s_cmd_work);
}

static void on_ble_pad_cmd(bool on)
{
    s_req_pad = on;
    atomic_set_bit(&s_flags, F_PAD);
    k_work_submit(&s_cmd_work);
}

static void on_ble_air_cmd(bool on)
{
    s_req_air = on;
    atomic_set_bit(&s_flags, F_AIR);
    k_work_submit(&s_cmd_work);
}

static void on_ble_session(bool notify_on)
{
    if (notify_on) {
        atomic_set_bit(&s_flags, F_SNAPSHOT);
        k_work_submit(&s_cmd_work);
    }
}

static void on_ble_ota_cmd(void)
{
    atomic_set_bit(&s_flags, F_OTA);
    k_work_submit(&s_cmd_work);
}

static void cmd_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);

    if (atomic_test_and_clear_bit(&s_flags, F_HEART)) {
        bool on = s_req_heart;
        haptic_set_mode(on ? HEART_NORMAL : HEART_STOPPED);
        s_heart_on = on;
        LOG_INF("[CMD] Heart %s (H%d)", on ? "NORMAL 72 bpm" : "STOPPED", on ? 1 : 0);
        send_event(PTYPE_HEART, on ? 1 : 0);
    }

    if (atomic_test_and_clear_bit(&s_flags, F_PAD)) {
        /* Pad events (attached / detached) are sent by the pad thread on change,
         * including the "detached" events when the listener is switched off. */
        aed_sensor_set_active(s_req_pad);
    }

    if (atomic_test_and_clear_bit(&s_flags, F_AIR)) {
        air_sensor_set_active(s_req_air);   /* calibration takes about 1 s */
    }

    if (atomic_test_and_clear_bit(&s_flags, F_ANNOUNCE)) {
        if (ble_service_is_connected()) {
            AnnouncePacket ap = cpr_protocol_build_announce(
                (uint16_t)atomic_inc(&s_packet_counter),
                s_device_id,
                battery_get_percentage());
            ble_service_send_announce(&ap);
        }
    }

    if (atomic_test_and_clear_bit(&s_flags, F_SNAPSHOT)) {
        /* App just enabled notify: send the current values once */
        send_event(PTYPE_HEART,     s_heart_on ? 1 : 0);
        send_event(PTYPE_PAD_CHEST, s_last_chest ? 1 : 0);
        send_event(PTYPE_PAD_HIP,   s_last_hip ? 1 : 0);
    }

    if (atomic_test_and_clear_bit(&s_flags, F_OTA)) {
        LOG_WRN("[CMD] OTA mode requested (O1) -> stopping sensors & rebooting");
        haptic_set_mode(HEART_STOPPED);
        s_heart_on = false;
        aed_sensor_set_active(false);
        air_sensor_set_active(false);

        /* Notify App using the same 15-byte CprPacket format before rebooting */
        send_event(PTYPE_OTA, 1);

#ifdef CONFIG_RETENTION_BOOT_MODE
        int rc = bootmode_set(BOOT_MODE_TYPE_BOOTLOADER);
        if (rc != 0) {
            LOG_ERR("bootmode_set failed (err %d)", rc);
        }
#else
        LOG_WRN("CONFIG_RETENTION_BOOT_MODE not enabled: rebooting into default slot");
#endif

        /* Allow BLE TX notify packet to flush over the air before reset */
        k_msleep(150);
        sys_reboot(SYS_REBOOT_COLD);
    }
}

/* =============================================================================
 * SENSOR EVENT HANDLERS (compression / recoil, from the IR sensor thread)
 * ============================================================================= */
static void on_compression_event(depth_result_t result)
{
    send_event(PTYPE_COMPRESSION, (int8_t)result);
}

static void on_recoil_event(depth_result_t result)
{
    send_event(PTYPE_COMPRESSION, (int8_t)result);
}

/* =============================================================================
 * ZEPHYR RTOS DEDICATED THREADS
 * ============================================================================= */

/* 1. Sensor Thread: Deterministic 1 kHz Sampling (Zero-Delay Optical Trigger) */
static void sensor_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    while (1) {
        ir_sensor_update_tick(TIMING_SENSOR_POLL_MS);
        k_msleep(TIMING_SENSOR_POLL_MS);
    }
}
K_THREAD_DEFINE(sensor_tid, STACK_SIZE_SENSOR, sensor_thread_entry, NULL, NULL, NULL,
                PRIORITY_SENSOR, 0, 0);

/* 2. Heartbeat Thread: Precise Lub-Dub Cardiac Motor Rhythms */
static void heart_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    while (1) {
        haptic_run_cycle();
    }
}
K_THREAD_DEFINE(heart_tid, STACK_SIZE_HEART, heart_thread_entry, NULL, NULL, NULL,
                PRIORITY_HEART, 0, 0);

/* 3. Pad Thread: 10 Hz 49E Hall pad detection (padChest = left, padHip = right).
 *    Sends an event only when a pad value changes. */
static void aed_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    while (1) {
        bool chest = false;
        bool hip   = false;

        aed_sensor_poll(&chest, &hip);      /* returns false, false while the listener is off */

        if (chest != s_last_chest) {
            s_last_chest = chest;
            send_event(PTYPE_PAD_CHEST, chest ? 1 : 0);
            LOG_INF("[PAD] padChest = %d", chest ? 1 : 0);
        }
        if (hip != s_last_hip) {
            s_last_hip = hip;
            send_event(PTYPE_PAD_HIP, hip ? 1 : 0);
            LOG_INF("[PAD] padHip = %d", hip ? 1 : 0);
        }

        k_msleep(aed_sensor_is_active() ? AED_SAMPLE_INTERVAL_MS : 100);
    }
}
K_THREAD_DEFINE(aed_tid, STACK_SIZE_AED, aed_thread_entry, NULL, NULL, NULL,
                PRIORITY_AED, 0, 0);

/* 4. Air Thread: 50 Hz breath detection. Event: 1 when a breath is detected,
 *    0 again after 0.5 s. */
static void air_thread_entry(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    int64_t off_at = 0;     /* time to send the "0", 0 = no pulse running */

    while (1) {
        if (air_sensor_is_active()) {
            bool is_air = false;
            if (air_sensor_update(&is_air) && is_air && off_at == 0) {
                send_event(PTYPE_AIR, 1);
                off_at = k_uptime_get() + BREATH_PULSE_MS;
                LOG_INF("[Breath] 1");
            }
            k_msleep(AIR_SAMPLE_INTERVAL_MS);
        } else {
            k_msleep(AIR_SAMPLE_INTERVAL_MS);
        }

        if (off_at != 0 && (k_uptime_get() >= off_at || !air_sensor_is_active())) {
            send_event(PTYPE_AIR, 0);
            off_at = 0;
            LOG_INF("[Breath] 0");
        }
    }
}
K_THREAD_DEFINE(air_tid, STACK_SIZE_AIR, air_thread_entry, NULL, NULL, NULL,
                PRIORITY_AIR, 0, 0);

/* =============================================================================
 * MAIN ENTRY POINT
 * ============================================================================= */
int main(void)
{
    LOG_INF("==================================================");
    LOG_INF(" CPR Monitor v%s [Zephyr RTOS No-LED]", FW_VERSION_STR);
    LOG_INF("==================================================");

    k_work_init(&s_cmd_work, cmd_work_handler);

    /* 1. Initialize Bare-Metal Drivers */
    ir_sensor_init();
    haptic_init();
    aed_sensor_init();
    air_sensor_init();
    battery_init();

    /* 2. Register Callback Handlers */
    ir_sensor_register_callbacks(on_compression_event, on_recoil_event);
    ble_service_register_callbacks(
        on_ble_heart_cmd,
        on_ble_announce_cmd,
        on_ble_pad_cmd,
        on_ble_air_cmd,
        on_ble_session,
        on_ble_ota_cmd
    );

    /* 3. Initialize BLE GATT & Advertising */
    int ret = ble_service_init();
    if (ret) {
        LOG_ERR("BLE initialization failed (err %d)", ret);
    }

    LOG_INF("System boot sequence complete. Active threads: Sensor, Heart, Pads, Air.");

    /* 4. Main Watchdog Loop (Every 5 seconds) */
    while (1) {
        uint8_t batt_pct = battery_get_percentage();
        ble_service_set_battery_level(batt_pct);

        /* Ensure advertising is active whenever disconnected */
        if (!ble_service_is_connected()) {
            ble_service_ensure_advertising();
        }

        LOG_INF("[HEALTH] State: %s | Battery: %u%% | CPM: %u",
                ble_service_is_connected() ? "CONNECTED" :
                (ble_service_is_advertising() ? "ADVERTISING" : "IDLE"),
                batt_pct,
                cpm_tracker_get_current_rate());

        k_msleep(5000);
    }

    return 0;
}
