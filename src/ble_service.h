/**
 * @file    ble_service.h
 * @brief   Zephyr BLE GATT Nordic UART Service (NUS) & Battery Service (BAS)
 * @version 10.0.0
 *
 * The mobile App is the BLE central and connects directly to the Manikin
 * (the AED is a separate device, also connected to the App).
 *
 * App -> Manikin commands (NUS RX, plain ASCII, 1 letter + digit):
 *   C or ?   announce request
 *   A0 / A1  pad listener off / on   (both pads wait for detection)
 *   B0 / B1  breath listener off / on
 *   H0 / H1  heart stopped / heart normal 72 bpm
 *   O1       reboot into OTA bootloader/loader mode
 *
 * Link security: LE Secure Connections only, authenticated (fixed passkey),
 * bonded. Every GATT attribute requires an authenticated, encrypted link.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "cpr_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Callbacks run in the BLE thread: keep them short (set a flag, submit work). */
typedef void (*ble_heart_callback_t)(bool normal);      /* H1 = true, H0 = false */
typedef void (*ble_announce_callback_t)(void);          /* C or ?                */
typedef void (*ble_pad_callback_t)(bool on);            /* A1 = true, A0 = false */
typedef void (*ble_air_callback_t)(bool on);            /* B1 = true, B0 = false */
typedef void (*ble_session_callback_t)(bool notify_on); /* App (un)subscribed    */
typedef void (*ble_ota_callback_t)(void);               /* O1 = enter OTA mode   */

void ble_service_register_callbacks(ble_heart_callback_t heart_cb,
                                    ble_announce_callback_t announce_cb,
                                    ble_pad_callback_t pad_cb,
                                    ble_air_callback_t air_cb,
                                    ble_session_callback_t session_cb,
                                    ble_ota_callback_t ota_cb);

int ble_service_init(void);

bool ble_service_is_connected(void);
bool ble_service_is_advertising(void);
int ble_service_start_advertising(void);
void ble_service_ensure_advertising(void);

/** Notify one 15 byte event packet (compression, breath, heart, padChest, padHip) */
int ble_service_send_packet(const CprPacket *pkt);

/** Notify the 20 byte announce packet (reply to C / ?) */
int ble_service_send_announce(const AnnouncePacket *pkt);

void ble_service_set_battery_level(uint8_t percentage);

#ifdef __cplusplus
}
#endif
