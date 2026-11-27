# Zenoh over Serial — Instruction Manual

**Connecting the ESP32 (braccio_ctrl_firmware) to a host PC through a USB-to-serial chip**

This manual describes how to run a Zenoh link over a plain UART wire between the ESP32
running `braccio_ctrl_firmware` (zenoh-pico) and a PC running a Zenoh router (`zenohd`),
using an external USB-to-UART adapter (CP2102, CH340, FT232, PL2303, ...).

```
                    USB                      TX ---------
   PC (zenohd)  <==========>  USB-UART chip  RX ---------   ESP32 (zenoh-pico)
   serial//dev/ttyUSB0                     GND ---------   serial/UART_2
   #baudrate=115200                        3V3 ---------   #baudrate=115200
```

The Zenoh *serial* link is a **binary framed protocol**: it is not printable text, and a
normal terminal (`screen`, `pio device monitor`) will only show garbage on that port.
Do not write `printf()` debug output on the same UART — every extra byte corrupts the
framing and the link will drop.

> **Heads-up — the firmware prints a lot on the console UART.** `data_handler()` logs
> every received message, and the control loop prints status lines every 500 ms. That is
> why the default Zenoh locator is `serial/UART_2` (GPIO17/GPIO16) and **not** `UART_0`
> (GPIO1/GPIO3 = console pins). Keep it that way unless you silence the console.

---

## 1. What you need

| Item | Notes |
|---|---|
| ESP32 board (ESP32 / ESP32-C6 devkit) | running `braccio_ctrl_firmware` |
| USB-to-serial adapter | **3.3 V logic** (CP2102, CH340G, FT232RL, PL2303). Set the voltage selector to 3.3 V if the board has one |
| 3–4 jumper wires (F-F or M-F) | TX, RX, GND, optionally 3V3 |
| PC with `zenohd` built with serial support | see section 5 |
| Permission to open the serial port | user in the `dialout` group (Linux) |

> **5 V warning:** the ESP32 is a 3.3 V device. Only use adapters whose I/O is 3.3 V, or
> add a level shifter. Some "FT232" boards output 5 V on TX when the selector is on 5 V.

> **Board already has USB?** Most classic ESP32 devkits already carry an on-board CP2102 /
> CH340 wired to UART0 (GPIO1/GPIO3). In that case the USB connector *is* your serial link
> and no external chip is needed. External adapters are needed for boards with native USB
> only (ESP32-C6/S3/C3 with USB-Serial-JTAG / USB-CDC) or when you want to keep UART0 free.

---

## 2. Wiring

Serial is crossed: the adapter's **TX goes to the ESP32's RX**, and vice versa.

| USB-UART adapter | ESP32 |
|---|---|
| TX | RX of the chosen UART (see table below) |
| RX | TX of the chosen UART |
| GND | GND (**always required**) |
| 3V3 | only if the ESP32 is not separately powered — do **not** feed 5 V |

### Which UART? (zenoh-pico ESP-IDF mapping)

The locator `serial/<device>#baudrate=<b>` accepts only these three names in this build
(see `lib/zenoh-pico/src/link/transport/serial/uart_espidf.c`):

| Locator address | UART | TX pin | RX pin | Notes |
|---|---|---|---|---|
| `UART_0` | UART0 | GPIO1 | GPIO3 | classic ESP32 console pins — see warning below |
| `UART_1` | UART1 | GPIO10 | GPIO9 | usually the safest choice on ESP32-C6 |
| `UART_2` | UART2 | GPIO17 | GPIO16 | **firmware default**; **not available on ESP32-C6** (only UART0/1) |

The pin form `serial/<tx>.<rx>#baudrate=...` is also parsed, but on ESP-IDF only the three
pairs above are accepted (they are mapped back to UART0/1/2). Arbitrary pin pairs are
rejected with `_Z_ERR_CONFIG_LOCATOR_INVALID`.

**UART0 warning:** GPIO1/GPIO3 are the default ESP-IDF console (`printf`) pins, and this
firmware prints constantly (see the control loop and `data_handler()`). If you use
`UART_0` for Zenoh the log bytes and the Zenoh frames share the same wires and the link
becomes unstable. Either:
- use `UART_1` / `UART_2` for Zenoh and leave UART0 for the console (current default), or
- use `UART_0` and remove/silence `printf()`/`ESP_LOGx()` on the console, or
- route the console to USB-Serial-JTAG (ESP32-C6/S3) and dedicate UART0 to Zenoh.

On **ESP32-C6** the boot console is normally on GPIO16 (TX) / GPIO17 (RX) or on the native
USB-Serial-JTAG; double-check your board datasheet before wiring. Note the C6 console pins
(GPIO16/17) are exactly the `UART_2` pins used by default on the ESP32 — on the C6 switch
the locator to `UART_1` and wire GPIO10 (TX) / GPIO9 (RX).

---

## 3. Configure and flash the firmware

### 3.1 Select the transport in the application

In `src/main_zenoh.c`:

```c
#define USE_SERIAL 1

#if USE_SERIAL == 1
    #define MODE "client"
    #define LOCATOR "serial/UART_2#baudrate=115200"   /* or UART_1 (C6) / UART_0 */
#else
    #define MODE "client"
    #define LOCATOR "tcp/192.168.1.4:7447"
#endif

#define KEYEXPR "braccio_control/positions"
```

How these are used (`app_main()`):

- With `USE_SERIAL == 1` the Wi-Fi init (`init_communication_wifi()`) is **skipped
  entirely** — no credentials, no `secrets.h` needed for serial operation.
- `MODE "client"` puts the locator into `Z_CONFIG_CONNECT_KEY`: the firmware **dials out**
  to the router. If you set `MODE "peer"` instead, the code puts it into
  `Z_CONFIG_LISTEN_KEY` and the firmware waits for the other side to open the link.
- `z_open()` is retried **forever, once per second**: `z_open()` consumes the config even
  on failure, so a fresh config is built on every attempt and the firmware never aborts if
  `zenohd` is not up yet. You see `Unable to open session, retrying...` until the link
  answers.
- After opening, the firmware starts the zenoh-pico background loops
  (`zp_start_read_task()`, `zp_start_lease_task()`) and declares a **subscriber** on
  `braccio_control/positions`. If the subscriber cannot be declared the firmware calls
  `exit(-1)`.

With `USE_SERIAL == 0` the firmware instead connects to Wi-Fi (STA mode, up to 5 retries,
credentials `ESP_WIFI_SSID` / `ESP_WIFI_PASS` from `include/secrets.h`, see
`include/secrets_example.h`) and runs Zenoh over TCP as a **client** toward
`tcp/192.168.1.4:7447` (edit the IP to your router's address).

### 3.2 Make sure the serial link feature is compiled in

zenoh-pico ships with serial links **disabled by default**
(`set(Z_FEATURE_LINK_SERIAL 0 ...)` in `lib/zenoh-pico/CMakeLists.txt`).

In this project the feature is already enabled for **both** PlatformIO environments via
`platformio.ini`:

```ini
[env:esp32dev]
build_flags =
  -DZENOH_ESPIDF
  -DESP_BOARD_M=1        ; 6 in [env:esp32dev_c6]
  -DZENOH_LOG_TRACE      ; only in esp32dev: verbose zenoh-pico logs on the console
board_build.cmake_extra_args = -DZ_FEATURE_LINK_SERIAL=1
```

**Important:** `Z_FEATURE_LINK_SERIAL` must be passed through
`board_build.cmake_extra_args`, **not** through `build_flags`. The generated
`include/zenoh-pico/config.h` (produced by CMake via `lib/zenoh-pico/extra_script.py`)
unconditionally `#define`s the feature macros, so a `-D` in `build_flags` would be
overridden. The extra CMake argument is the only supported switch here.

Other build-flag facts from the code:

- `-DZENOH_ESPIDF` selects the ESP-IDF platform inside zenoh-pico.
- `-DESP_BOARD_M=1` (ESP32 classic) / `-DESP_BOARD_M=6` (ESP32-C6) selects the I2C pins in
  `src/pca9685_i2c_hal.c` (see section 6.1). Anything else fails the build with
  `no esp32 board selected`.
- `-DZENOH_LOG_TRACE` (currently only in the `esp32dev` env) turns on trace-level
  zenoh-pico logging on the console UART; remove it once the link is stable.

If the feature is off, `z_open()` fails and you will see
`_Z_ERR_CONFIG_LOCATOR_INVALID` / "Link not supported" errors at startup.

### 3.3 Build and flash

```bash
# ESP32 classic
pio run -e esp32dev -t upload
# ESP32-C6
pio run -e esp32dev_c6 -t upload
```

**Stop `zenohd`, `pio device monitor` and any other program holding the port before
flashing** — the port is exclusive. Baud rate for monitoring is 115200
(`monitor_speed = 115200` in `platformio.ini`).

---

## 4. Prepare the host serial port (Linux)

```bash
ls -l /dev/ttyUSB* /dev/ttyACM*          # find your adapter, e.g. /dev/ttyUSB0
groups                                   # must include 'dialout' (or 'uucp' on Arch)
sudo usermod -aG dialout $USER           # then log out and back in
```

Tip: give the adapter a stable name with a udev rule and use
`/dev/serial/by-id/...` instead of `/dev/ttyUSB0`, so the locator survives re-plugging.

Make sure nothing else opened the port (`ModemManager` sometimes grabs `ttyACM*`):

```bash
sudo lsof /dev/ttyUSB0
```

---

## 5. Run the Zenoh router on the PC

Serial support in the Rust Zenoh stack is behind the `transport_serial` cargo feature.
Build `zenohd` with it (release binaries may not include it):

```bash
git clone https://github.com/eclipse-zenoh/zenoh
cd zenoh
git checkout 1.10.1   # MUST match the vendored zenoh-pico version (see below)
cargo build --release --bin zenohd --no-default-features \
    --features transport_tcp --features transport_serial
```

The repository ships a helper, `build_zenoh.sh`, which does the same thing differently:

```bash
git clone -b api-changes https://github.com/eclipse-zenoh/zenoh
cd zenoh
cargo build --bin zenohd --no-default-features --features transport_tcp --features transport_serial
RUST_LOG=debug ./target/debug/zenohd --no-multicast-scouting \
    -l "serial//dev/ttyUSB1#baudrate=115200" -l "tcp/127.0.0.1:7447"
```

Note the differences: the script checks out the `api-changes` **branch** (not the 1.10.1
tag), builds a **debug** binary (`./target/debug/zenohd`) and uses `/dev/ttyUSB1` — adapt
the device path to your adapter.

> **Version match is mandatory on the serial link.** The Zenoh serial wire format
> changed incompatibly: since `z-serial` 0.3 / zenoh ~1.2 (Dec 2024) every frame carries a
> 1-byte `kind` header (INIT/ACK/RESET handshake flags) between COBS overhead and the
> length field. Older routers (`z-serial` 0.2.x, e.g. zenoh 1.0.x or stock 2022-era builds)
> parse the `kind` byte as part of the length and fail every frame with
> `CRC does not match Received 00 ...`. The firmware vendors **zenoh-pico 1.10.1**
> (`lib/zenoh-pico/version.txt`), so the router must be built from **zenoh 1.10.1**
> (which pins `z-serial 0.3.1`) or from a branch carrying the same serial framing.

Start the router listening on the serial link **and** on TCP, so tools can attach over
localhost:

```bash
RUST_LOG=debug ./target/release/zenohd \
    --no-multicast-scouting \
    -l "serial//dev/ttyUSB0#baudrate=115200" \
    -l "tcp/127.0.0.1:7447"
```

Notes on the locator syntax (easy to get wrong):

- Host (Rust zenoh): `serial//dev/ttyUSB0#baudrate=115200` — **two slashes**, because the
  address is the absolute path `/dev/ttyUSB0`.
- macOS: `serial//dev/tty.usbserial-0001#baudrate=115200`
- Windows: `serial//COM3#baudrate=115200`
- Firmware (zenoh-pico): `serial/UART_2#baudrate=115200` — **one slash**, the address is a
  device name (`UART_0`/`UART_1`/`UART_2`) or `<txpin>.<rxpin>`.
- The `#baudrate=` value must match on both ends. This project uses **115200** everywhere
  (Zenoh link and `monitor_speed`).

When the wiring and configuration are right, `zenohd` with `RUST_LOG=debug` logs the
accept/open of the serial link right after the ESP32 boots (the firmware is a *client*:
it initiates the connection, so `zenohd` must already be listening).

---

## 6. What the firmware does with the data

The firmware subscribes to

```
braccio_control/positions
```

and decodes the payload as **6 consecutive IEEE-754 `float`s** (4 bytes each, native
little-endian on ESP32, 24 bytes total — `ze_deserializer_deserialize_float()` copies the
raw bytes, so the publisher must use the same byte order):

| # | struct field | meaning | PCA9685 channel |
|---|---|---|---|
| 1 | `rot1` | base rotation | 0 |
| 2 | `arm1_up` | arm joint 1 | 1 |
| 3 | `arm2_up` | arm joint 2 | 2 |
| 4 | `arm3_up` | arm joint 3 | 4 *(channel 3 unused)* |
| 5 | `rot_grasp` | wrist rotation | 5 |
| 6 | `grasp` | gripper | 6 |

Every received message sets `receiving_msg = 1` and is printed on the console as
`msg: ...` by `data_handler()`.

### 6.1 Hardware setup performed at boot

- **PCA9685** servo driver on I2C, address `0x40` (`I2C_ADDRESS_PCA9685`, the default
  address is used — `USE_I2C_ADDRESS = I2C_DEFAULT_ADDRESS`; sub-addresses 1–3 and the
  all-call address are supported by the code but not selected).
- **I2C pins** (`src/pca9685_i2c_hal.c`, chosen by `ESP_BOARD_M`):

  | Board | `ESP_BOARD_M` | SDA | SCL | bus |
  |---|---|---|---|---|
  | ESP32 classic | `1` | GPIO21 | GPIO22 | I2C_NUM_0, 100 kHz |
  | ESP32-C6 | `6` | GPIO8 | GPIO6 | I2C_NUM_0, 100 kHz |

- PCA9685 oscillator 25 MHz, PWM frequency **50 Hz** (20 ms period), auto-increment on,
  sleep mode normal. A hard init failure calls `exit(-1)`.
- **Buttons** (`src/main_zenoh.c`): `EM_PB` = GPIO32 (emergency) and `RUN_PB` = GPIO36
  (start) are configured as inputs. ⚠️ The control loop currently reads **GPIO1/GPIO2**
  instead and then forces `em_ok = 1; enable_pb = 1;` (`TODO test gpio`), i.e. the buttons
  are **bypassed in the current build**. Beware: GPIO1 is also UART0 TX.

### 6.2 Command conversion (angle → PWM pulse)

Each field is clamped to a joint-specific input range and then mapped linearly to a pulse
width in ms (`conv_ctrl_*()` in `src/main_zenoh.c`; the pulse is turned into a PCA9685
duty cycle as `pulse_ms / 20 ms * 100 %`):

| field | input clamp | pulse at input = 0 | pulse at input = 1 | pulse formula |
|---|---|---|---|---|
| `rot1` | [-90, 90] | 0.6 ms | 2.2 ms | `0.6 + x·(2.2−0.6)` |
| `arm1_up` | [-38.07, 90] | 0.55 ms | 1.4 ms | `0.55 + x·(1.4−0.55)` |
| `arm2_up` | [-90, 90] | 0.55 ms | 2.0 ms | `0.55 + x·(2.0−0.55)` |
| `arm3_up` | [-90, 90] | 0.6 ms | 2.2 ms | `0.6 + x·(2.2−0.6)` |
| `rot_grasp` | [0, 180] | 0.6 ms | 2.1 ms | `0.6 + x·(2.1−0.6)` |
| `grasp` | [0, 1] | 0.6 ms | 1.2 ms | `0.6 + x·(1.2−0.6)` |

> ⚠️ **Read the formula column carefully.** As written, `min + x·(max−min)` uses the raw
> (clamped) input directly as the interpolation factor, so only inputs in **0 … 1** land
> inside the `min … max` pulse window — the clamp limits shown are the *input* clamps from
> the code. Sending degree values such as 90 produces pulses far outside the 0.6–2.2 ms
> servo window. If your publisher sends degrees, verify the scaling on a bench test first.

### 6.3 Control state machine

The `while(1)` loop in `app_main()` runs a 3-state machine (with `em_ok` = emergency
button level, `enable_pb` = start button level):

| state | behaviour | transitions |
|---|---|---|
| 0 — idle | waits 500 ms, prints `waiting msg` | `em_ok == 0` → stay (prints `emergency button pressed`); `receiving_msg == 1` → state 1 |
| 1 — armed | prints `waiting pressing start button`, waits 500 ms | `em_ok == 0` → state 0; `enable_pb == 1` → state 2 |
| 2 — running | clears `receiving_msg`, drives all 6 servos (channels 0,1,2,4,5,6) to the last received positions, waits 200 ms | `em_ok == 0` → state 0; if no new message within **10 cycles ≈ 2 s** (`cnt > 10`) → state 0 with `too much time is passed from the last message` |

So: publish at least every ~2 s while in state 2, or the arm stops and drops back to idle.
Each `servo_pwm_drive()` call also logs `Servo drive: Duty cycle -> ...ms` on the console.

---

## 7. Test end-to-end

### 7.1 Quick test with the Zenoh CLI examples

```bash
# terminal A (subscriber, to see what the firmware sends back, if any)
cargo run --release --bin z_sub --features transport_tcp -- --connect tcp/127.0.0.1:7447 -k "braccio_control/**"
```

### 7.2 Publish motor positions from Python

```python
import time, struct
import zenoh

conf = zenoh.Config()
conf.insert_json5("connect/endpoints", '["tcp/127.0.0.1:7447"]')
session = zenoh.open(conf)

key = "braccio_control/positions"
# rot1, arm1_up, arm2_up, arm3_up, rot_grasp, grasp  (see the clamp/pulse table in 6.2!)
values = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

while True:
    session.put(key, struct.pack("<6f", *values))
    time.sleep(0.05)   # 20 Hz; keep well under the 2 s state-2 timeout
```

Expected result: the servos driven by the PCA9685 move to the commanded positions, the
firmware prints `msg: ...` per received sample and `receiving_msg` is set in its control
loop.

### 7.3 Verification checklist

1. Adapter enumerates: `ls /dev/ttyUSB0`.
2. Firmware boots and prints its init messages **before** the Zenoh session starts.
3. `zenohd` (RUST_LOG=debug) shows the serial link open/accept.
4. A `put` on `braccio_control/positions` from the PC reaches the ESP32 within ~100 ms
   (visible as `msg: ...` on the console).
5. No re-connections in the `zenohd` log while idle (a flapping link usually means
   electrical or framing problems).
6. Servo pulses stay inside the expected window (see 6.2) before mounting the arm.

---

## 8. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `Permission denied` on `/dev/ttyUSB0` | user not in `dialout` | `sudo usermod -aG dialout $USER`, re-login |
| `No such file or directory` / device changes name | adapter re-enumerated | use `/dev/serial/by-id/...` |
| `Resource busy` when flashing | `zenohd` or monitor still open | stop them first |
| `z_open()` fails on the ESP32 | `Z_FEATURE_LINK_SERIAL` not compiled in | see section 3.2 (pass it via `board_build.cmake_extra_args`) |
| `Invalid locator` on the ESP32 | unknown device name or pin pair | use `UART_0`, `UART_1` or `UART_2` only |
| Link never comes up | TX/RX not crossed, GND missing | swap TX/RX, connect GND |
| Link up then drops / garbage errors | `printf()` on the same UART, or baudrate mismatch | silence console logs; make both ends 115200 |
| `CRC does not match Received 00 Computed ...` in `zenohd` | router built with old `z-serial` 0.2.x (old frame format, no `kind` byte) | rebuild `zenohd` from zenoh 1.10.1 with `transport_serial` (section 5) |
| Garbage on the terminal | normal — Zenoh serial is binary framed | use `zenoh` tools, not a terminal |
| Works at 115200 but not higher | poor wiring / long jumpers | shorten wires, keep GND next to TX/RX |
| Nothing at all after flash | adapter at 5 V, or wrong voltage selector | switch to 3.3 V logic |
| `Unsupported serial baudrate` on the host | host TTY layer has no speed for that rate | use a standard rate (115200) |
| ESP32-C6: `uart_driver_install` errors | `UART_2` selected (does not exist on C6) | use `UART_0` or `UART_1` (and mind the console pins) |
| `_z_connect_serial ... -99` right after boot | INIT/ACK handshake timed out (1 s): no Zenoh peer answered on the wire | start `zenohd` on the port first, check TX/RX crossing and GND (see below) |
| `uart_wait_tx_done` / `uart_flush_input: uart driver error`, `ALREADY NULL` | harmless cleanup noise after a failed `z_open()` (the UART is closed twice) | ignore; fix the handshake failure above |
| `Unable to open session, retrying...` forever | router not listening on that port | expected retry loop (1 s); check `zenohd` and the locator |
| Servos jump to extreme positions | input values interpreted with the raw pulse formula (section 6.2) | send normalized 0…1-scale inputs or fix the conversion |
| Buttons do nothing | `em_ok`/`enable_pb` are forced to 1 in the loop (`TODO test gpio`) | expected in the current build; wire GPIO32/36 and fix the reads |
| Console flooded with `msg: ...` / `em ok ...` | debug prints in `data_handler()` and the control loop | expected; keep Zenoh off UART0 |
| Servo works but wrong joint | channel map: `arm3_up` is on channel **4** (3 is skipped) | check the table in section 6 |
| `no esp32 board selected` at build | `ESP_BOARD_M` missing/wrong | `1` for esp32dev, `6` for esp32dev_c6 |
| Wi-Fi mode fails to connect | wrong credentials in `include/secrets.h` | copy `secrets_example.h` and fill in SSID/password |

---

## 9. References

- `src/main_zenoh.c` — locator, mode, key expression, payload decoding, servo conversion,
  state machine, button handling
- `platformio.ini` — environments, build flags, `board_build.cmake_extra_args = -DZ_FEATURE_LINK_SERIAL=1`
- `build_zenoh.sh` — helper to build and run `zenohd` with TCP + serial listeners
- `src/pca9685_i2c_hal.c` / `include/pca9685_i2c.h` — I2C pins per board, PCA9685 address map
- `src/wifi_connection.c` / `include/secrets_example.h` — Wi-Fi fallback path (`USE_SERIAL 0`)
- `lib/zenoh-pico/src/link/transport/serial/uart_espidf.c` — ESP32 UART name → pin mapping
- `lib/zenoh-pico/src/link/transport/upper/serial_protocol.c` — locator parsing
- `lib/zenoh-pico/version.txt` — vendored zenoh-pico version (1.10.1)
- Zenoh serial blog post: https://zenoh.io/blog/2022-08-12-zenoh-serial/
- zenoh-pico docs: https://zenoh-pico.readthedocs.io/
- zenoh-pico on the Pico (serial locator syntax): https://zenoh.io/blog/2025-01-08-introducing-raspberry-pi-pico-support-in-zenoh-pico/