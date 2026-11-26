# Zenoh over Serial — Instruction Manual

**Connecting the ESP32 (braccio_ctrl_firmware) to a host PC through a USB-to-serial chip**

This manual describes how to run a Zenoh link over a plain UART wire between the ESP32
running `braccio_ctrl_firmware` (zenoh-pico) and a PC running a Zenoh router (`zenohd`),
using an external USB-to-UART adapter (CP2102, CH340, FT232, PL2303, ...).

```
                    USB                      TX ---------
   PC (zenohd)  <==========>  USB-UART chip  RX ---------   ESP32 (zenoh-pico)
   serial//dev/ttyUSB0                     GND ---------   serial/UART_x
   #baudrate=115200                        3V3 ---------   #baudrate=115200
```

The Zenoh *serial* link is a **binary framed protocol**: it is not printable text, and a
normal terminal (`screen`, `pio device monitor`) will only show garbage on that port.
Do not write `printf()` debug output on the same UART — every extra byte corrupts the
framing and the link will drop.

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
| `UART_1` | UART1 | GPIO10 | GPIO9 | usually the safest choice on ESP32 |
| `UART_2` | UART2 | GPIO17 | GPIO16 | **not available on ESP32-C6** (only UART0/1) |

The pin form `serial/<tx>.<rx>#baudrate=...` is also parsed, but on ESP-IDF only the three
pairs above are accepted (they are mapped back to UART0/1/2). Arbitrary pin pairs are
rejected with `_Z_ERR_CONFIG_LOCATOR_INVALID`.

**UART0 warning:** GPIO1/GPIO3 are the default ESP-IDF console (`printf`) pins. If you use
`UART_0` for Zenoh and the firmware also prints logs, the log bytes and the Zenoh frames
share the same wires and the link becomes unstable. Either:
- use `UART_1` / `UART_2` for Zenoh and leave UART0 for the console, or
- use `UART_0` and remove/silence `printf()` on the console, or
- route the console to USB-Serial-JTAG (ESP32-C6/S3) and dedicate UART0 to Zenoh.

On **ESP32-C6** the boot console is normally on GPIO16 (TX) / GPIO17 (RX) or on the native
USB-Serial-JTAG; double-check your board datasheet before wiring.

---

## 3. Configure and flash the firmware

### 3.1 Enable the serial transport in the application

In `src/main_zenoh.c` set `USE_SERIAL` to `1`:

```c
#define USE_SERIAL 1
#if USE_SERIAL == 1
    #define MODE "peer"
    #define LOCATOR "serial/UART_0#baudrate=115200"   /* or UART_1 / UART_2 */
#else
    #define MODE "client"
    #define LOCATOR "tcp/192.168.1.4:7447"
#endif
```

With `USE_SERIAL == 1` the firmware skips the Wi-Fi init and opens a Zenoh **peer**
session directly on the UART.

### 3.2 Make sure the serial link feature is compiled in

zenoh-pico ships with serial links **disabled by default**
(`set(Z_FEATURE_LINK_SERIAL 0 ...)` in `lib/zenoh-pico/CMakeLists.txt`). Enable it, either
by changing that value to `1` or by passing it at CMake configure time:

```
-DZ_FEATURE_LINK_SERIAL=1
```

Also required (already in `platformio.ini`):

```ini
build_flags =
  -DZENOH_ESPIDF
  -DESP_BOARD_M=6
```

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
cargo build --release --bin zenohd --features transport_serial
```

> **Version match is mandatory on the serial link.** The Zenoh serial wire format
> changed incompatibly: since `z-serial` 0.3 / zenoh ~1.2 (Dec 2024) every frame carries a
> 1-byte `kind` header (INIT/ACK/RESET handshake flags) between COBS overhead and the
> length field. Older routers (`z-serial` 0.2.x, e.g. zenoh 1.0.x or stock 2022-era builds)
> parse the `kind` byte as part of the length and fail every frame with
> `CRC does not match Received 00 ...`. The firmware vendors **zenoh-pico 1.10.1**, so the
> router must be built from **zenoh 1.10.1** (which pins `z-serial 0.3.1`).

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
- Firmware (zenoh-pico): `serial/UART_0#baudrate=115200` — **one slash**, the address is a
  device name or `<txpin>.<rxpin>`.
- The `#baudrate=` value must match on both ends. This project uses **115200** everywhere.

When the wiring and configuration are right, `zenohd` with `RUST_LOG=debug` logs the
accept/open of the serial link right after the ESP32 boots.

---

## 6. Test end-to-end

The firmware subscribes to the key expression

```
braccio_control/positions
```

and decodes the payload as **6 consecutive IEEE-754 `float`s** (4 bytes each, native
little-endian on ESP32, 24 bytes total), in this order:

| # | field | meaning |
|---|---|---|
| 1 | `rot1` | base rotation |
| 2 | `arm1_up` | arm joint 1 |
| 3 | `arm2_up` | arm joint 2 |
| 4 | `arm3_up` | arm joint 3 |
| 5 | `rot_grasp` | wrist rotation |
| 6 | `grasp` | gripper |

### 6.1 Quick test with the Zenoh CLI examples

```bash
# terminal A (subscriber, to see what the firmware sends back, if any)
cargo run --release --bin z_sub --features transport_tcp -- --connect tcp/127.0.0.1:7447 -k "braccio_control/**"
```

### 6.2 Publish motor positions from Python

```python
import time, struct
import zenoh

conf = zenoh.Config()
conf.insert_json5("connect/endpoints", '["tcp/127.0.0.1:7447"]')
session = zenoh.open(conf)

key = "braccio_control/positions"
# rot1, arm1_up, arm2_up, arm3_up, rot_grasp, grasp  (values are used as-is by the firmware)
values = (90.0, 90.0, 90.0, 90.0, 90.0, 90.0)

while True:
    session.put(key, struct.pack("<6f", *values))
    time.sleep(0.05)
```

Expected result: the servos driven by the PCA9685 move to the commanded positions and the
firmware sets `receiving_msg = 1` in its control loop.

### 6.3 Verification checklist

1. Adapter enumerates: `ls /dev/ttyUSB0`.
2. Firmware boots and prints its init messages **before** the Zenoh session starts.
3. `zenohd` (RUST_LOG=debug) shows the serial link open/accept.
4. A `put` on `braccio_control/positions` from the PC reaches the ESP32 within ~100 ms.
5. No re-connections in the `zenohd` log while idle (a flapping link usually means
   electrical or framing problems).

---

## 7. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `Permission denied` on `/dev/ttyUSB0` | user not in `dialout` | `sudo usermod -aG dialout $USER`, re-login |
| `No such file or directory` / device changes name | adapter re-enumerated | use `/dev/serial/by-id/...` |
| `Resource busy` when flashing | `zenohd` or monitor still open | stop them first |
| `z_open()` fails on the ESP32 | `Z_FEATURE_LINK_SERIAL` not compiled in | see section 3.2 |
| `Invalid locator` on the ESP32 | unknown device name or pin pair | use `UART_0`, `UART_1` or `UART_2` only |
| Link never comes up | TX/RX not crossed, GND missing | swap TX/RX, connect GND |
| Link up then drops / garbage errors | `printf()` on the same UART, or baudrate mismatch | silence console logs; make both ends 115200 |
| `CRC does not match Received 00 Computed ...` in `zenohd` | router built with old `z-serial` 0.2.x (old frame format, no `kind` byte) | rebuild `zenohd` from zenoh 1.10.1 with `transport_serial` (section 5) |
| Garbage on the terminal | normal — Zenoh serial is binary framed | use `zenoh` tools, not a terminal |
| Works at 115200 but not higher | poor wiring / long jumpers | shorten wires, keep GND next to TX/RX |
| Nothing at all after flash | adapter at 5 V, or wrong voltage selector | switch to 3.3 V logic |
| `Unsupported serial baudrate` on the host | host TTY layer has no speed for that rate | use a standard rate (115200) |
| ESP32-C6: `uart_driver_install` errors | `UART_2` selected (does not exist on C6) | use `UART_0` or `UART_1` |
| `_z_connect_serial ... -99` right after boot | INIT/ACK handshake timed out (1 s): no Zenoh peer answered on the wire | start `zenohd` on the port first, check TX/RX crossing and GND (see below) |
| `uart_wait_tx_done` / `uart_flush_input: uart driver error`, `ALREADY NULL` | harmless cleanup noise after a failed `z_open()` (the UART is closed twice) | ignore; fix the handshake failure above |
| `Unable to open session!` then `abort()` | old firmware aborted on first failure | current firmware retries `z_open()` every second until the link answers |

---

## 8. References

- `src/main_zenoh.c` — locator, mode and key expression used by the firmware
- `lib/zenoh-pico/src/link/transport/serial/uart_espidf.c` — ESP32 UART name → pin mapping
- `lib/zenoh-pico/src/link/transport/upper/serial_protocol.c` — locator parsing
- Zenoh serial blog post: https://zenoh.io/blog/2022-08-12-zenoh-serial/
- zenoh-pico docs: https://zenoh-pico.readthedocs.io/
- zenoh-pico on the Pico (serial locator syntax): https://zenoh.io/blog/2025-01-08-introducing-raspberry-pi-pico-support-in-zenoh-pico/