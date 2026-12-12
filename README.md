# CPR BLE Zephyr RTOS Controller (No LED Build)

Ultra-low-latency, deterministic CPR Training Monitor firmware running on **Zephyr RTOS v4.x** for the **ESP32-C3 Super Mini**.

> **Firmware v10.0.0:** the mobile App now connects **directly** to the Manikin **and** directly to the AED.
> The Manikin no longer connects to the AED (the old `@` bridge was removed).
> `bin/zephyr.bin` is the OLD firmware: rebuild before flashing (see section 7).
> This version has not been compiled or run yet; test with nRF Connect first.

---

## 1. System Overview (star topology, the App is the hub)

```
                  ┌─────────────────────────┐
                  │    Mobile Application   │
                  │   (BLE central, hub)    │
                  └───────┬─────────┬───────┘
         BLE link 1       │         │       BLE link 2
   passkey, bonded, NUS   │         │   passkey, bonded, NUS
                          ▼         ▼
            ┌──────────────────┐   ┌──────────────────┐
            │  CPR Manikin     │   │  AED Controller  │
            │  "CPR_106"       │   │  "AED_001"       │
            │  (peripheral)    │   │  (peripheral)    │
            └──────────────────┘   └──────────────────┘
                 Manikin and AED never talk to each other.
```

The App reads the pads from the Manikin and decides when to enable the AED shock button (command `S1`).

---

## 2. Hardware Pinout (ESP32-C3 Super Mini)

| Pin | Devicetree Node | Type | Hardware Mapping |
| :--- | :--- | :--- | :--- |
| **GPIO 0** | `adc0` (channel@0) | `ADC1_CH0` | 49E Linear Hall Sensor: **padChest** (= left pad) |
| **GPIO 1** | `adc0` (channel@1) | `ADC1_CH1` | 49E Linear Hall Sensor: **padHip** (= right pad) |
| **GPIO 2** | `adc0` (channel@2) | `ADC1_CH2` | Battery Voltage Divider (2:1, 100kΩ/100kΩ) |
| **GPIO 3** | `ir1_pin` | `gpio-keys` | Optical IR Shallow Sensor (Active-LOW) |
| **GPIO 4** | `ir2_pin` | `gpio-keys` | Optical IR Good Depth Sensor (Active-LOW) |
| **GPIO 6** | `motor_pwm_0` | `ledc0` PWM | 200 Hz Haptic Motor PWM for Lub-Dub heartbeats |
| **GPIO 8** | `i2c0` (SDA) | I2C Bus | Mouth Airway Pressure / Breath Sensor (BMP280 / HW-611) |
| **GPIO 9** | `i2c0` (SCL) | I2C Bus | Mouth Airway Pressure / Breath Sensor (BMP280 / HW-611) |

---

## 3. Commands (App -> Manikin, NUS RX, plain ASCII)

| Command | Action |
| :--- | :--- |
| **`C`** or **`?`** | Announce request: Manikin replies with the 20-byte ANNOUNCE packet |
| **`A0`** / **`A1`** | Pad listener off / on. `A1` calibrates **both** pads (pads must be detached) and starts waiting for detection |
| **`B0`** / **`B1`** | Breath listener off / on (BMP280 calibrates for about 1 s) |
| **`H0`** / **`H1`** | Heart stopped / heart normal pulse (72 bpm) |
| **`O1`** | Enter OTA mode (sends `0x0B` = `1` packet, sets boot flag if enabled, and reboots) |

Unknown commands are ignored. The old commands (`A2`, `M`, `E`, `D`, `K`, `S`, `B` single beat, `H2`, `H3`, `SHOCK_*`, `@...`) were removed.
When the App disconnects, the Manikin stops everything (heart stopped, pad and breath listeners off).

---

## 4. Events (Manikin -> App, NUS TX notify, 15-byte `CprPacket`)

Events are sent **only when a value changes**. When the App enables notify, the current values (heart, padChest, padHip) are sent once (snapshot).

| Type | Event | Value (byte 10) |
| :---: | :--- | :--- |
| `0x02` | compression | `-1` recoil failed, `0` idle, `1` shallow, `2` good |
| `0x05` | breath | `1` when a breath is detected, `0` again after 0.5 s |
| `0x06` | heart mode | `0` off, `1` normal pulse |
| `0x07` | padChest (= padLeft) | `0` detached, `1` attached |
| `0x08` | padHip (= padRight) | `0` detached, `1` attached |
| `0x0B` | ota | `1` when entering OTA mode (`O1`) |
| `0x01` | announce (20 bytes) | reply to `C` / `?`: battery, deviceID, name, device type |

| Offset | Field | Type | Description |
| :---: | :--- | :--- | :--- |
| **[0..1]** | `magic` | `uint8_t[2]` | `0xC9`, `0xC2` |
| **[2]** | `version` | `uint8_t` | `0x06` |
| **[3]** | `type` | `uint8_t` | event type (table above) |
| **[4..7]** | `timestamp` | `uint32_t` | Little-endian millisecond uptime |
| **[8..9]** | `id` | `uint16_t` | Rolling packet index |
| **[10]** | `value` | `int8_t` | event value |
| **[11..13]** | `deviceID` | `uint8_t[3]`| Last 3 bytes of Bluetooth MAC |
| **[14]** | `checksum` | `uint8_t` | XOR of bytes [0..13] |

The old `PTYPE_AED` (`0x04`) is no longer sent by the Manikin. AED events come from the AED itself.

---

## 5. BLE Security

* LE Secure Connections only, **fixed passkey** (`BLE_PASSKEY` in `src/cpr_config.h`, default `654321`). **Change it per unit** and print it on the label.
* Every GATT attribute needs an authenticated + encrypted link (`BT_GATT_PERM_*_AUTHEN`).
* One bonded App (`BT_MAX_PAIRED=1`), bond stored in flash (NVS via Zephyr Settings).
* Not implemented yet: button-triggered pairing mode and advertising only to the bonded App.

---

## 6. Sensor Channels

* **Pads:** both pads are read together while the listener is on (`A1`), 10 Hz, 16-sample oversampling, hysteresis and 2-sample confirm.
* **Compression depth:** optical IR sensors on **GPIO 3** (Shallow) and **GPIO 4** (Good depth) polled at 1 kHz with a 20 µs glitch filter.
* **Breath:** BMP280 pressure sensor on **I2C0 (GPIO 8/9)** sampled at 50 Hz.
* **Haptic:** dual-pulse cardiac cycle (Lub-Dub, 330 ms) via LEDC PWM on **GPIO 6**.

---

## 7. Build & Flash Instructions

```powershell
# Environment setup
$env:ZEPHYR_BASE="C:\zephyrproject\zephyr"
$env:ZEPHYR_TOOLCHAIN_VARIANT="cross-compile"
$env:CROSS_COMPILE="C:/Users/sedhu/AppData/Local/Arduino15/packages/esp32/tools/esp-rv32/2601/bin/riscv32-esp-elf-"

# Configure and build (no overlay needed any more)
cmake -G Ninja -B build -S . -DBOARD=esp32c3_devkitm -DCMAKE_C_FLAGS="-BC:/zb/as_bin/ -fno-lto -fno-use-linker-plugin"
ninja -C build zephyr/zephyr.elf
python -m esptool --chip esp32c3 elf2image --ram-only-header --flash-mode dio --flash-freq 80m --flash-size 4MB -o bin/zephyr.bin build/zephyr/zephyr.elf

# Flash
python -m esptool --chip esp32c3 --port COM7 --baud 921600 write_flash 0x0 bin/zephyr.bin
```

Bond storage needs the board's `storage_partition` (flash). If the build complains about it, check the flash layout of `esp32c3_devkitm`.

---

## 8. Repository Layout

```
CPR_BLE_Zephyr_Controller_No_LED/
├── bin/zephyr.bin                 ← OLD precompiled binary (rebuild!)
├── src/
│   ├── main.c                     ← Entry point, event sending, command work, sensor threads
│   ├── cpr_config.h               ← Pinout, timings, passkey, packet type codes
│   ├── cpr_protocol.c / .h        ← 15-byte & 20-byte packet serialization
│   ├── ble_service.c / .h         ← BLE peripheral: NUS, security, command parser
│   ├── ir_sensor.c / .h           ← 1 kHz optical compression sensing
│   ├── haptic.c / .h              ← Cardiac PWM haptic driver
│   ├── aed_sensor.c / .h          ← Dual 49E Hall sensor driver (padChest + padHip)
│   ├── air_sensor.c / .h          ← BMP280 airway pressure breath detector
│   └── battery.c / .h             ← ADC battery monitor
├── _removed_aed_bridge/           ← Old AED central bridge (not built, kept for reference)
├── app.overlay                    ← Devicetree overlay
├── CMakeLists.txt, Kconfig, prj.conf
└── README.md
```

---

## 9. Related Firmware

* **External AED Shock Controller (Zephyr RTOS):** `CPR_Zephyr_AED_Controller-master` (same App link design, commands `C ? P0 P1 S0 S1`)
