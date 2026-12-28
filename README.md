# ESPHome Toshiba AB

ESPHome hardware and component support for Toshiba central air-conditioning and
ESTIA hydronic heat-pump systems that communicate over the two-wire **AB bus**.

> This project is not suitable for most domestic split systems that are controlled only
> by an infrared remote, although some models do use the AB Bus and are compatible

<img src="hardware/v3.3_SMD/v3_3_SMD.JPG" width="60%" alt="Toshiba AB v3.3_SMD board"> <img src="card.JPG" width="30%" alt="Assembled Toshiba AB board">

## Changelog

### November 2026 — v3.3 DIY hardware revision

The new [v3.3 board](hardware/v3.3/README.md) brings the v3.3_SMD design to DIY
builders with a mix of through-hole and SMD components for easier hand
soldering. Improved noise filtering, including a **3.6 Ω limiting resistor on
the 3.3 V supply path ahead of the large 3300 µF capacitor**, reduces noise
injected onto the AB line compared with earlier designs. It is more tolerant of
DC/DC buck converter brand choice; **RESINE and DEXU are recommended**.

Pin assignments remain the same as v3.2: **TX GPIO12, RX GPIO13**, with no
ESPHome configuration changes required. See the [build instructions](hardware/v3.3/README.md)
and [design files](hardware/v3.3/). For factory assembly and automatic USB
flashing, the [v3.3_SMD version](hardware/v3.3_SMD/README.md) remains available.

### October 2026 — v3.3_SMD hardware and protocol improvements

The new [v3.3_SMD board](hardware/v3.3_SMD/README.md) is designed for affordable
factory assembly, with SMD components and just two electrolytic capacitors to
solder yourself. It introduces less noise into the AB circuit and supports USB
flashing without pressing a boot button. It is functionally equivalent to v3.2
and uses the same pins and ESPHome configuration.

At the last price check, two boards with factory assembly cost approximately
**AUD 120 / EUR 75 including shipping**, with the two capacitors fitted by the
end user. See the [ordering and assembly instructions](hardware/v3.3_SMD/README.md)
and [design files](hardware/v3.3_SMD/).

ESTIA R32 functionality has also improved, thanks to contributions from
[**@sndrsmnk**](https://github.com/sndrsmnk) and
[**@Muschu**](https://github.com/Muschu). Thanks to
[**@ernout-worth**](https://github.com/ernout-worth) for improvements to TU2C.

### July 2026 — TU2C and ESTIA R410A support

The TU2C protocol is now fully functional, thanks to contributions from
[@yvertman](https://github.com/yvertman) and
[@Dieghito72](https://github.com/Dieghito72).

Thanks to [@JuhaniVu](https://github.com/JuhaniVu), the first-generation Toshiba
ESTIA R410A frame format is fully implemented. Select `frame_format: estia` and
use a 2400 baud, 8N1 UART (`parity: NONE`). See the
[complete R410A configuration](estia_R410A_example.yaml).

### May 2026 — ESTIA R32 and protocol improvements

Thanks to [@7tobias](https://github.com/7tobias), Toshiba R32 ESTIA Series 1
systems are supported. The component can detect the normal TCC-Link, HM and
ESTIA R32/A0 formats, and address assignment avoids duplicate-address E09
errors. Thanks to [@mtthidoteu](https://github.com/mtthidoteu), HM-format support
and hardware UART operation improve compatibility and stability.

### Hardware releases

- **[v3.3](hardware/v3.3/README.md):** DIY assembly with mixed through-hole/SMD
  parts, improved noise filtering and a 3.6 Ω supply limiting resistor; same
  pins as v3.2.

- **[v3.3_SMD](hardware/v3.3_SMD/README.md):** lower-cost factory assembly,
  automatic USB flashing and reduced AB-circuit noise; same pins as v3.2.

- **[v3.2](hardware/v3.2/README.md):** revised UART pins, a 3300 µF 3.3 V rail
  capacitor, easier-to-solder USB-C, boot/reset buttons, a power-selection jumper
  and easier assembly.
- **[D1 mini](hardware/D1%20mini/README.md):** a simpler board designed with
  [@issalig](https://github.com/issalig), using RX D7 and TX D8.


## About this project

The component decodes traffic between a Toshiba indoor unit and its wired remote,
reports the system to ESPHome/Home Assistant, and sends commands as a wall remote
would. It supports:

- conventional **air-to-air systems** using classic TCC-Link, its HM variation,
  or the now fully functional TU2C protocol;
- **ESTIA hydronic systems**, including tested R410A and R32 generations;
- operation alongside a wall remote or, where supported, autonomous operation.

The hardware is an ESP8266/ESP-12 interface board designed in EasyEDA. It powers
from the AB line (or USB for initial flashing only, no comms) and converts the AB bus to
UART safely. **Do not connect the AB terminals directly to an ESP UART.**

### Hardware requirements and application range

You need a supported ESPHome board/interface from the [`hardware`](hardware/)
folder (or an electrically equivalent reader/writer circuit), access to the
unit's wired **A/B remote terminals**, and an ESPHome/Home Assistant installation.
The current board has been used with Toshiba central/commercial HVAC, multi-split
indoor units that expose an AB wired-controller connection, and ESTIA heat pumps.

Model names are useful hints, not guarantees: Toshiba has used different
protocols within related product ranges. Confirm that your unit has an AB port,
then use the selection tables below and the
[protocol/frame-format reference](docs/frame_formats.md).

## Start here: flash and connect the board

These essential installation steps are deliberately kept visible rather than
inside a collapsible section. Read the complete [hardware guide](docs/hardware.md)
before building a board or substituting components.

### 1. Flash ESPHome over USB

1. Start with [`example.yaml`](example.yaml), or copy the minimal configuration
   from the air-to-air/ESTIA section below. Add your normal ESPHome Wi-Fi, API,
   OTA and secrets settings.
2. Select the UART pins for your board: v3.3, v3.3_SMD and v3.2 use TX `GPIO12`
   and RX `GPIO13`; v3 uses TX `GPIO10` and RX `GPIO13`;
   D1 mini uses TX `D8` and RX `D7`. Also select the parity and optionally the
   `frame_format` required by your AC system in the tables below.
4. **Do not connect the A/B wires yet.** Put the board's power-selection jumper/switch
   (if fitted) in the **USB** position, then attach it to the computer with a data-capable USB cable.
6. In the ESPHome dashboard, open the device and choose **Install → Plug into
   this computer**, or run `esphome run your-device.yaml` from the ESPHome CLI
   and select the USB serial port. Follow ESPHome's
   [first-device connection guide](https://esphome.io/guides/physical_device_connection/)
   if the serial device is not detected.
7. v3.3_SMD enters flashing mode automatically; no boot-button press is needed.
   For v3.3 and v3.2, connect the USB while continuing to hold **BOOT**. When the
   upload finishes, confirm that the device boots, joins Wi-Fi and appears in
   ESPHome/Home Assistant. Later firmware updates can be installed over Wi-Fi.

### 2. Connect the board to the AC system

> **Electrical safety:** completely isolate the HVAC system at the distribution
> board before opening the wired controller or indoor unit. Hazardous voltages
> may be present nearby.

1. Disconnect USB and switch off/isolate the complete HVAC system.
2. Remove the wired controller cover and locate its two **A/B remote-bus**
   terminals (or use the indoor unit's documented A/B controller terminals).
   Loosen the terminal screws without removing the existing controller wires.
3. Run a two-core cable from those A and B terminals to the board's A and B
   screw terminals. v3+ boards accept either polarity.
4. With both USB and the AC still disconnected, move the board's power selector
   (if fitted) to **AB**. 
5. Check the wiring, refit the controller cover, restore HVAC power, and inspect
   the ESPHome logs for valid frames and a connected state before sending any
   commands.

The board is connected **in parallel** with the wired controller; it does not
replace or interrupt the existing A/B pair. Autonomous operation without a wall
controller is possible too.
[`complete_example.yaml`](complete_example.yaml).

The A/B screws on a typical wired-controller PCB look like this:

![A/B terminals on the back of a Toshiba wired controller](https://github.com/issalig/toshiba_air_cond/blob/master/pcb/remote_back_pcb.jpg?raw=true)

<details>
<summary><strong>Hardware design, construction, installation and case</strong></summary>

The v3.2, v3.3 and v3.3_SMD boards include AB-line power conversion, noise filtering,
a comparator receiver and a transistor writer. Isolate the HVAC system before
opening a controller or changing AB wiring. Select USB power for initial flashing
and AB power only after USB power has been disconnected.

Board fabrication files, schematics, bills of materials, assembly advice,
installation steps and enclosure details are collected in the
[hardware guide](docs/hardware.md). Go directly to a board revision:

- [v3.3](hardware/v3.3/README.md) — DIY soldering, improved filtering and reduced AB-line noise
- [v3.3_SMD](hardware/v3.3_SMD/README.md) — designed for factory assembly and automatic USB flashing
- [v3.2](hardware/v3.2/README.md) — previous full board
- [D1 mini](hardware/D1%20mini/README.md) — simpler modular variant
- [v3](hardware/v3/README.md) and [v1](hardware/v1/README.md) — older revisions
- [all hardware and printable case files](hardware/)

</details>

<details>
<summary><strong>Air-to-air systems (conventional air conditioning)</strong></summary>

### Choosing a protocol

Air-to-air units use one of three supported AB protocol variations:

| Variation | Typical systems and examples | UART | `frame_format` |
| --- | --- | --- | --- |
| **TCC-Link** | Most established central/commercial systems. Tested examples include indoor `RAV-SM1103DT-A` and `MMD-AP0366BHP1-E` with `RBC-AMT32E`/`RBC-AMT54E` controllers; repository reports also include `RAV-SM802BT-E`. | 2400 baud, **8E1** (`EVEN`) | `auto` (recommended) or `normal` |
| **HM (TCC-Link variation)** | Newer RAV-HM/RAV-RM systems. Examples reported in this repository include `RAV-RM801BTP-E` + `RAV-GM801ATP-E`, `RAV-RM801KRTP-E`, and `RAV-HM561KRTP-E`. HM retains TCC-Link semantics but uses a different envelope. | 2400 baud, **8E1** (`EVEN`) | `auto` or `hm` |
| **TU2C** | Common in newer **U-series** systems; examples include `RAS-M16U2MUVG`, `RAS-M24U2DVG-E` and `M07U2DVG-E`. TU2C support is fully functional, but it is not auto-detected. | 2400 baud, **8N1** (`NONE`) | `tu2c` |

For byte-level differences, aliases and detection behavior, read
[Toshiba AB protocol frame formats](docs/frame_formats.md).

With `frame_format: hm` you can also choose how the board transmits:

```yaml
    frame_format: hm
    hm_transmit_framing: classic   # default; or hm
```

Leave it at the default, which works on every system we've tested; HM units accept both, and `hm` gives
the stronger CRC-16 check. It needs `frame_format: hm` (not `auto`). The external sensor's report
(`report_sensor_temp`, from address `0x42`) stays classic with either setting, because it has never been
seen in HM. Raw frames go out exactly as you write them.

### Minimal ESPHome configuration

This is the complete component-specific portion for TCC-Link and HM. Add your normal
ESPHome device, API and OTA sections. For TU2C, change both highlighted
settings to `parity: NONE` and `frame_format: tu2c`.

```yaml
logger:
  baud_rate: 0

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password
  output_power: 10dB        # Recommended, lowers the noise created by power spikes and prevents reboots when flashing OTA. Defaults to 20dB.
                          #10dB typically gets good wifi coverage unless in a weak signal area, can be any number of dB between 8.5dB to 20.5dB

external_components:
  - source: github://makusets/esphome-toshiba-ab

uart:
  tx_pin: GPIO12       # GPIO10 on v3; GPIO15 on v1; D8 on D1 mini
  rx_pin: GPIO13       # D7 on D1 mini
  baud_rate: 2400
  parity: EVEN         # NONE for TU2C
  rx_buffer_size: 2048

climate:
  - platform: toshiba_ab
    name: "Toshiba AC"
    id: toshiba_ac
    frame_format: auto # use tu2c for TU2C systems or hm for HM systems
```

See [`complete_example.yaml`](complete_example.yaml) for autonomous operation,
addresses, temperature reporting, diagnostic sensors, power estimation and all
other air-to-air options. [`example.yaml`](example.yaml) is a ready-to-edit,
smaller device configuration.

### Optional BME280

The boards expose I²C so a BME280 can publish local temperature, humidity and
pressure. Its temperature can also be sent to the air conditioner as the room
temperature. The relevant I²C, sensor and `report_sensor_temp` YAML belongs in
the example configuration rather than this overview; see
[`complete_example.yaml`](complete_example.yaml).

</details>

<details>
<summary><strong>Hydronic systems (Toshiba ESTIA)</strong></summary>

### Tested generations and protocols

ESTIA changed protocol between the R410A and R32 generations. Both are supported,
but their UART parity and frame-format settings are not interchangeable.

| Generation | Protocol | Example/tested models | UART | `frame_format` |
| --- | --- | --- | --- | --- |
| **R410A / first generation** | First-generation ESTIA, TU2C-style wrapped frames | R410A ESTIA systems using first-generation wired controllers | 2400 baud, **8N1** (`NONE`) | `estia` (must be explicit) |
| **R32** | ESTIA A0 protocol | Series 1 `HWT-1101HRW-E` outdoor + `HWT-1101XWHT9W-E` indoor; `HWT-1102S21SM3W-E` is also reported in the repository | 2400 baud, **8E1** (`EVEN`) | `a0` |



### Minimal R410A configuration

```yaml
uart:
  tx_pin: GPIO15
  rx_pin: GPIO13
  baud_rate: 2400
  parity: NONE

climate:
  - platform: toshiba_ab
    name: "Toshiba Estia R410A"
    frame_format: estia
```

Use [`estia_R410A_example.yaml`](estia_R410A_example.yaml) for the complete R410A configuration,
including auto curve adjustment, sensors and runtime switches.
See the [R410A configuration guide](docs/estia_first_gen_configuration.md) for
optional indicators, feature switches and physical-controller scheduling conflicts.


### Minimal R32 configuration

```yaml
uart:
  tx_pin: GPIO15
  rx_pin: GPIO13
  baud_rate: 2400
  parity: EVEN

climate:
  - platform: toshiba_ab
    name: "Toshiba Estia R32"
    frame_format: a0
```

Use [`estia_R32_example.yaml`](estia_R32_example.yaml) for the complete R32 configuration,
including optional demand emulation, sensors and runtime switches.

### Optional BME280

A BME280 may be connected to the board's I²C header to expose local temperature,
humidity and pressure in ESPHome. ESTIA-specific control and polling do not
require it. Keep the actual BME280 configuration in the appropriate complete
YAML file if you choose to add one.

</details>

## Advanced features and development

### Read unit sensors (service monitor codes)

The board can poll the indoor unit's service-monitor values, the same ones a wired remote's
Monitor function shows, through `sensors:` under the climate. Outdoor-unit values are relayed by
the indoor unit, so the board asks its own indoor unit for them. On UL u-series VRF models (HM)
temperatures are whole °F; the component publishes them in °C. The code table, with the values
read on a u-series VRF and the codes known only from the service manual, is in
[docs/frame_formats.md](docs/frame_formats.md#monitor-codes-u-series-vrf-ul-models).

```yaml
climate:
  - platform: toshiba_ab
    frame_format: hm
    monitor_temperature_unit: fahrenheit    # u-series UL; default legacy (raw / 2 - 15 °C)
    monitor_code_table: vrf_u_series        # default scales by code; default none
    sensors:
      - address: 0x19          # outdoor air TO (u-series VRF)
        interval: 1min
        sensor:
          name: "Outdoor Temperature"
          unit_of_measurement: "°C"
          device_class: temperature
          accuracy_decimals: 1
      - address: 0x10          # high pressure Pd; div10 from the vrf_u_series table
        interval: 2min
        sensor:
          name: "High Pressure"
          unit_of_measurement: "psi"
          accuracy_decimals: 1
```

`scale:` is optional: `raw`, `temperature`, `div10`, `mul10`, `mul100` or a number. With
`monitor_code_table: none` (the default) an omitted scale means raw × 1, except TA and TCJ, which
are temperatures; `vrf_u_series` takes it from the u-series table. Codes that
answer "not available" three times in a row are asked again only every 30 minutes. Single-split
units may use a different code list (see `complete_example.yaml`); on u-series VRF, `0x61` is not
a monitor code and outdoor air is `0x19`.

With `frame_format: normal` or `hm`:

- **TA (`0x02`, intake air):** every reading is published, but only a plausible one is used for the
  regular temperature report to the unit (below). A value outside `intake_air_valid_range` (default
  0–45 °C) is not used. A step of more than 8 °C from the last value used is held, and used only if
  the next reading is within 1 °C of it.
- **Temperature codes:** on HM, the raw value `FF E1` (−31 °F) means "not available" and is never
  published or used.
- **Any `sensors:` entry:** an optional `valid_range` (in published units) drops values outside it.

The first rejection in a row is logged at INFO with the code and raw value, and repeats at VERBOSE.

```yaml
    intake_air_valid_range: {min: 0, max: 45}   # default
    sensors:
      - address: 0x05          # discharge TD
        valid_range: {min: -20, max: 130}
        sensor:
          name: "Discharge Temperature"
```

The regular temperature report (`0x55`, sent by the header remote or with
`always_report_temperature`) uses the external sensor if its value is in that range. Otherwise it
uses the last plausible TA − 0.5 °C if that is under 10 minutes old, and otherwise the target
temperature. A value outside the range is never sent: with none of the three available, the report
is skipped.

### Read E8 numbers (Normal and HM)

Units also answer a second set of numbers, called E8 here after the byte that marks them. A `sensors:`
entry reads one with `source: e8` (the indoor unit) or `source: outdoor_e8` (the outdoor unit, through the
indoor one). For example how hard the indoor unit is calling for heat or cooling, from 0 (not calling) to 15,
seen only on a u-series VRF system:

```yaml
    sensors:
      - source: e8
        address: 0x94
        interval: 60s
        valid_range: { min: 0, max: 15 }
        sensor:
          name: "Call Level"
          accuracy_decimals: 0
          state_class: measurement
          icon: mdi:gauge
          filters:
            - timeout: 3min        # unknown if it stops answering
```

An answer has up to six bytes, and an entry can take some of them:

```yaml
      - source: outdoor_e8
        address: 0x3A
        first_byte: 0              # the answer is six bytes; use the first two
        byte_count: 2
        scale: div10
        interval: 60s
        sensor:
          name: "Compressor Speed E8"
```

| Option | Default | Meaning |
|---|---|---|
| `source` | `monitor` | `monitor` (a service monitor code, above), `e8` or `outdoor_e8`. |
| `first_byte` | `0` | E8 only: the first byte to use, 0 to 5. |
| `byte_count` | the whole answer | E8 only: how many bytes, 1 to 4. An answer longer than 4 bytes needs it. |

- **Values** are unsigned, high byte first. They are published as a float, so a four-byte counter above
  16,777,216 loses its last digits.
- **`scale`** takes the same names and factors as above; without it you get the raw value. There is no
  built-in table of E8 numbers, because most meanings are still inferred. `scale: temperature` is a
  different formula here and uses one byte: raw / 2 − 24 °C up to 160, raw − 104 °C above.
- **An answer that doesn't fit the entry** isn't published. It is logged once per entry.
- **Several entries may use one number** with different bytes: one answer updates them all.
- **Same queue as the monitor codes:** one question at a time, at least 1 s apart, in turn (up to 32
  waiting), with the same pause after "busy", the same 30-minute back-off after three "not available", and
  nothing during a setting session, a power restore or a monitor scan, or when read-only.
- **`frame_format`** must be `auto`, `normal` or `hm`. With `auto`, the first question waits until the bus is
  identified.
- **Don't also ask E8 numbers from a lambda** on the same board. An answer doesn't say which number it is
  for, so if both have a question waiting, the answers can't be told apart.

Each answer is logged at DEBUG with all its bytes, for example `E8 id=0x94 raw=0F` or
`Outdoor E8 id=0x19 raw=00000465`. The frames are in
[docs/frame_formats.md](docs/frame_formats.md#e8-reads-indoor-and-outdoor).

### Watch numbers in the log (Normal and HM)

For debugging, `watch:` asks numbers as `sensors:` entries do, but the answers go only to the log. While
its switch is on (off by default; it keeps its state over a restart), every number is asked once per
`interval`, spread out over it, through the same queue as the sensors.

```yaml
climate:
  - platform: toshiba_ab
    # ...
    watch:
      switch: "Watch"
      interval: 60s               # default 60s, at least 10s
      monitor: [0x0E, 0xE1]       # monitor codes
      e8: [0x90, 0x95, 0x97]      # indoor E8 numbers
      outdoor_e8: [0x1B, 0x20]    # outdoor E8 numbers
```

At least one of the three lists is needed. Each answer is one INFO line, tag `e8_watch`, with the bytes as
received:

```text
E8 90 value F0
out E8 1B value 00 00 14 EC
mon E1 value 00 14
E8 84 not available
```

`busy` and `no answer` are logged the same way. A number that is also a `sensors:` entry is asked once when
both are due, and that answer is both published and logged. `0xFF` is refused in every list: as a monitor
code it is a command that clears the outdoor unit's fault code. A question takes about a second, so keep
the lists short enough to fit in the interval beside the sensors: the queue holds 32, and logs a warning
when it has to drop one.

### Snapshot of a long list (Normal and HM)

`snapshot:` reads a long list of numbers in one go, as fast as the bus allows, and writes the answers to
the log. It runs when its button is pressed or, while its switch is on, once every `interval`.

```yaml
climate:
  - platform: toshiba_ab
    # ...
    snapshot:
      button: "Snapshot"
      switch: "Snapshot every hour"   # off by default; keeps its state over a restart
      interval: 60min                 # default and minimum
      quiet_time: 250ms               # 250 to 500 ms, default 500 ms
      monitor: [0x02, 0x04]
      e8: [0x90, 0x95]
      outdoor_e8: [0x05, 0x1B]
```

At least one of the three lists and a `button` or a `switch` are needed; `0xFF` is refused in every list.
The monitor codes are asked first, then the E8 numbers, then the outdoor E8 numbers:

```text
start snapshot scan: heap 18776 free, 10232 largest block
start state: mode HEAT, setpoint 18.0 C, room 23.5 C
E8 90 value F0
out E8 05 value 00 B3
end snapshot scan: asked 107, value 107, not available 0, busy 0, no answer 0, complete; 65 s; heap 18504 free, 10232 largest block
end state: mode HEAT, setpoint 18.0 C, room 23.5 C
```

The lines have tag `e8_scan`, at INFO. A change of mode or setpoint meanwhile is logged and doesn't stop it.

- **Regular polling is paused** and carries on afterwards. Commands and `report_sensor_temp`'s temperature
  report still go out, ahead of the next question.
- **`quiet_time`** is the bus quiet before each of the snapshot's own questions, counted from the last byte
  heard, plus a random 0 to 50 ms. Everything else keeps its 500 ms, and nothing is sent around the unit's
  ping. The wired remote waits up to 180 ms before it talks, so 250 ms is the lowest value.
- A number with no answer in 2.5 s, or a busy one, is asked once more after 1 s. After a missing answer the
  next question waits, so that a late one is not taken for it. Five numbers in a row without an answer end
  the snapshot.
- It doesn't start, and stops at once, in setting mode, with a fault code, in read-only mode or before the
  board is registered. Like `setting_mode:`, it therefore also stops the board's own traffic while a
  setting session is detected.
- The first hourly turn is at least 2 minutes after boot. A turn that can't start is skipped and logged,
  except one held up by a running scan or by raw frames: that one is logged once and tried again every
  minute until it starts.
- Nothing starts within 10 s of the last `toshiba_ab.send_raw_frame`, so that a snapshot or scan doesn't
  break into a DN scan run from YAML. A button press is refused, with the reason in the log and the progress
  sensor. The board's own announce doesn't count.

`monitor_scan:`'s stop button and progress sensor, if configured, work for a snapshot too.

### Scan every monitor code (Normal and HM)

To find out which monitor codes your system answers, add a `monitor_scan:` block. Pressing its
button asks for codes `0x00`–`0xFE` once each, with the board's ordinary monitor query, and logs
one line per code (tag `tcc_link.scan`, INFO):

```text
SCAN code=0x19 result=ok raw=0x002B ms=118
SCAN code=0x06 result=a2 ms=121
SCAN code=0x2F result=timeout ms=5000
SCAN code=0x70 result=a3 ms=130 retried=1
SCAN code=0x41 result=other ms=125 frame=EF:00:80:00:5A:00:01
SCAN done answered=41 a2=180 a3=0 timeout=35 other=0 elapsed=612s
```

`ok` is a value reply (`raw` is the unconverted 16-bit value), `a2` is "not available", `a3` is
"busy" (asked again once after 10 s, then recorded), `timeout` is no reply within `reply_timeout`,
`other` is any other reply, with its payload. Nothing is scaled or converted in these lines.

| Option | Default | |
|---|---|---|
| `button` | required | Starts the scan. |
| `stop_button` | none | Aborts a running scan. |
| `e8_button` / `outdoor_e8_button` | none | Scans every indoor or outdoor E8 number (see below). |
| `progress` | none | Text sensor: `0x3A/0xFF`, `done: 41 answered`, `aborted: setting mode`, `refused: …`. |
| `reply_timeout` | `5s` | Wait for one reply (1–60 s). |
| `spacing` | `1s` | Minimum gap between queries (1–60 s). Not used with `quiet_time`. |
| `quiet_time` | none | `250ms`–`500ms`: ask as a snapshot does, instead of `spacing` (see below). |
| `max_pause` | none | `60s`–`120s`: after this long, let normal polling run for a minute (see below). |
| `memory_scan` | `false` | Builds the memory scan (see below). |
| `first_code` / `last_code` | `0x00` / `0xFE` | Range to scan. Code `0xFF` clears the outdoor unit's check code, so it is never queried: it logs `SCAN code=0xFF result=skipped`. |

```yaml
climate:
  - platform: toshiba_ab
    # ...
    monitor_scan:
      button: Scan Monitor Codes
      stop_button: Stop Monitor Scan
      progress: Monitor Scan Progress
```

While a scan runs, regular polling is paused and raw frames are dropped, with a warning. Commands (climate, function
switches, the night operation re-send and the setpoint limit correction), `report_sensor_temp`
frames, the room temperature report and the keep-alive still go out, ahead of the next scan query:
without the report a u-series head raises E03 after about three minutes. TA can't be polled during a
scan, so the report keeps using the last reading from before it. Scan replies are not published to any sensor and do not
count toward the A2 back-off. The scan aborts, and does not resume, if a field-setting session
starts, if `read_only` is turned on or if the bus format changes; it will not start while one of
those applies, while another scan runs or before the board is registered. A reply that arrives
after its code timed out is dropped, but one that arrives after the *next* query was sent cannot be
told apart (replies carry no code), which is why the spacing is kept. A full
scan of 256 codes takes about 5 minutes if every code answers promptly (about 1.1 s each), about 26
minutes if none answers (6 s each), and at worst about 68 minutes (every code busy once, then
silent). Keep the logger at INFO for `tcc_link.scan`, save the log, then:

```sh
python3 tools/parse_monitor_scan.py esphome.log -o scan.csv
```

writes a CSV with the code, result, raw value (hex and decimal), the raw read as whole °F in °C and
as ÷10, and the code's name from `docs/frame_formats.md`, and prints a summary.

#### Scan every E8 number

`e8_button` and `outdoor_e8_button` ask `00`–`FE` of indoor or outdoor E8 in the same way:

```yaml
    monitor_scan:
      button: Scan Monitor Codes
      e8_button: Scan E8
      outdoor_e8_button: Scan Outdoor E8
      stop_button: Stop Monitor Scan
```

The lines are those of a `snapshot:` (tag `e8_scan`), with `scan E8` or `scan outdoor E8` in the start and
end lines. `reply_timeout` and `spacing` apply; a busy number is asked again once after 10 s, and one with
no answer is not asked again. A full scan takes about 6 minutes at `spacing: 1s` if nearly every number answers, so commands
and the temperature report go out meanwhile. As a snapshot, it doesn't run with a fault code showing, and
with either button configured the board stops its own traffic while a setting session is detected. The
answers are not parsed by `tools/parse_monitor_scan.py`.

#### Faster scans, with breaks for normal polling

```yaml
    monitor_scan:
      button: Scan Monitor Codes
      progress: Monitor Scan Progress
      quiet_time: 250ms   # 250 to 500 ms
      max_pause: 100s     # 60 to 120 s
```

Both apply to the monitor, E8 and memory scans, and both are off unless given.

- **`quiet_time`** is the snapshot's sending rule: each question goes after this much quiet, counted from the
  last byte heard, plus a random 0 to 50 ms, with no minimum spacing. After a missing answer the next
  question still waits, so that a late one is not taken for it.
- **`max_pause`:** after this long the scan stops asking, regular polling runs for 60 s, and the scan carries
  on where it was. A reading that came due while the scan ran is asked at the start of the break, so with
  `100s` a sensor polled every 60 s waits about 160 s at most. The progress sensor shows `waiting`, and both
  moments are logged. Raw frames are dropped through the break too. There is no break when fewer than 10
  questions are left. A snapshot has none.

With both, a full monitor or E8 scan takes about 3½ minutes.

#### Memory scan

`0C` reads the memory of the indoor or outdoor unit (that it is memory is **inferred**). With
`memory_scan: true` it is started from a lambda:

```yaml
climate:
  - platform: toshiba_ab
    id: ac
    # ...
    monitor_scan:
      button: Scan Monitor Codes
      stop_button: Stop Monitor Scan
      progress: Monitor Scan Progress
      quiet_time: 250ms
      memory_scan: true
button:
  - platform: template
    name: Scan Indoor Memory
    on_press:
      - lambda: id(ac).start_memory_scan(false, 0x0000, 0x00FF);  // outdoor, first, last
```

> A memory scan log can contain a unit's **serial number**: an indoor unit's at `0010`–`001F` and again at
> `0680`–`068F`, the outdoor unit's at `0030`–`003F`. Check the log before sharing it.

At the start of every scan the size of a read is found: 16 bytes, or 8, 4 or 2 if the unit doesn't give that
many correctly. The expected time is logged and shown when it starts. A scan never asks for more than 16
bytes: the indoor units tried give no more (asked for 32 they send 16, asked for 24 they send 8), and after a
32-byte read an outdoor unit left questions unanswered for about a minute.

On u-series VRF indoor units the memory is `0000`–`07FF`; `0800`–`08FF` is refused.

```text
start scan 0C: 0000 to 00FF, about 13 s; heap 18776 free, 10232 largest block
0C size check: 16 bytes ok
0C 0040 size 8F value 00 00 00 00 00 00 00 00 84 03 00 00 00 00 00 00
end scan 0C: asked 16, value 16, not available 0, busy 0, no answer 0, complete; 12 s; heap 18504 free, 10232 largest block
```

An outdoor read's line starts with `out`, and a refused read says so:

```text
out 0C 0000 size 81 value E2 02
0C 0800 size 8F not available
```

A read with no answer or a busy one is asked once more (after 1 s, or 10 s when busy), then logged. Five
reads in a row without an answer end the scan, and so do 256 addresses in a row that are refused. Zeros are
data. The rest is as for an E8 scan: what stops it, commands and the temperature report first, the stop
button and the progress sensor.

In simulation with `quiet_time: 250ms` and `max_pause: 100s`, `0000`–`00FF` takes about 12 s at 16 bytes and
1½ minutes at 2; `0000`–`0FFF` about 4 minutes at 16 bytes and 33 minutes at 2.

#### Running scans from a lambda

`start_monitor_scan()`, `start_e8_scan(esphome::toshiba_ab::ReadSource::E8)` (or `::OUTDOOR_E8`),
`start_memory_scan(outdoor, first, last)` and `start_snapshot()` return whether the scan started.
`scan_running()` is true while one runs. `scan_end()` then gives `ScanEnd::COMPLETE`, `STOPPED`, `REFUSED` or
`ENDED_EARLY`, and `scan_end_reason()` the reason for the last two.

### Field-setting sessions (u-series VRF)

The full DN setting session of an RBC-AWSU52 wired remote (`12/61`, `12/64`) stops every indoor unit
in the system, and they come back off. Opening the field menu alone doesn't. Changing the energy-saving
percentage starts a session too, but stopped only the air handler in the captures. A session was also
captured on 2026-12-20 while clock sync was being toggled, but turning it off on 2026-12-22 sent
nothing. Energy saving, soft cooling, night operation and Silent mode don't start one. While a session
runs, monitor replies are garbage.

The guard against this is off by default. With `frame_format: normal` or `hm`, configuring
`setting_mode`, `restore_power_after_setting_mode: true`, `restore_power_switch` or
`setting_mode_hint` turns it on. The component then detects the session from the bus
([frame details](docs/frame_formats.md#field-setting-sessions-rbc-awsu52-field-menu)) and holds its
monitor queries, its regular temperature report and Home Assistant commands until the units have
settled. It never sends setting frames itself. At the exit marker the regular temperature report
resumes and one is sent at once, because a header remote's first status after a session is the
master's reply to it (one more goes out after 20 s without a status).

| Option | Default | Meaning |
|---|---|---|
| `setting_mode` | none | Optional binary sensor, and turns the guard on: on while a session runs or settles. |
| `setting_mode_settle_time` | `60s` | Wait after the first status following the session's exit. |
| `intake_air_valid_range` | `{min: 0, max: 45}` | Range of the values the regular temperature report may send, °C ([above](#read-unit-sensors-service-monitor-codes)). |
| `sensors:` … `valid_range` | open | Per-entry valid range in published units. |
| `restore_power_after_setting_mode` | `false` | Turn the unit back on after a session if it was on before. |
| `restore_power_switch` | none | Optional switch to turn the restore off at runtime (restores to on by default). |
| `uncommanded_off_window` | `20min` | Wall-head bus without a hint: how recent an off may be to count as "on before". |
| `setting_mode_hint` | none | Id of a binary sensor mirroring another board's `setting_mode`. |
| `setting_mode_hint_status` | none | Id of that provider's status binary sensor (online/offline). |

#### Turning the unit back on

The board remembers whether its unit was on when the session started, and turns the unit back on
(power only, as Home Assistant would) once the guard clears: after the exit marker, the first status
and the settle time. Back-to-back sessions keep the first session's snapshot. The restore is
confirmed by an ACK and a status with power on within 30 s. Without power on it is retried once,
then given up with a WARN. With no ACK, or an `A3` reply, the unit may be in a new session: the guard
returns and the restore waits for that session's exit, once (up to 30 minutes). A power command from
any other remote, a power or mode change from Home Assistant, or turning `restore_power_switch` off
cancels a pending restore. The restore is not sent after a failsafe clear.

A wall head on its own bus never sees the session start. There, without a hint, the board infers
"on before" at the exit marker: the unit is off now, it turned off within `uncommanded_off_window`
before the marker, and no power-off was commanded on the bus (by this board or any wired remote).
**An IR remote's power-off is not visible on the bus, so one in that window is undone.** The log says
so at INFO when it infers.

To avoid that, give the wall-head board the air handler board's `setting_mode` as a hint. The hint
turning on acts like a local enter frame: it starts the guard and takes the snapshot, so an earlier
IR power-off stays off. The hint turning off counts as an exit marker only if the local bus hasn't
shown one, and the unit is turned back on only after this bus shows its own exit (`10/62` or the
master's `95`/`98` re-init, then status). A hint that sends nothing for 60 s, or whose provider
status is off, is ignored, and the board falls back to inference. While the hint works but showed
no session, an exit marker doesn't infer anything. Don't add filters to the mirrored sensor: the
component adds its own to see every packet.

```yaml
# Air handler board (provider)
udp:
packet_transport:
  platform: udp
  encryption:                   # the provider encrypts; it answers pings itself
    key: !secret transport_key
  binary_sensors:
    - air_handler_setting_mode
climate:
  - platform: toshiba_ab
    setting_mode:
      id: air_handler_setting_mode
      name: Setting Mode

# Wall-head board (consumer)
udp:
packet_transport:
  platform: udp
  ping_pong_enable: true        # needed for the status sensor
  ping_pong_recycle_time: 30s   # offline after about a minute (default 600s)
  providers:
    # The provider's esphome name.
    - name: toshiba-air-handler
      encryption:
        key: !secret transport_key
binary_sensor:
  - platform: packet_transport
    provider: toshiba-air-handler
    id: air_handler_setting_mode_hint
    remote_id: air_handler_setting_mode
  - platform: packet_transport
    provider: toshiba-air-handler
    type: status
    id: air_handler_online
climate:
  - platform: toshiba_ab
    setting_mode_hint: air_handler_setting_mode_hint
    setting_mode_hint_status: air_handler_online
```

Tested with `esphome config` on ESPHome 2026.11.0. packet_transport resends every binary sensor at
each `update_interval` (15 s by default) as well as on change, so the 60 s staleness limit allows
three missed updates. The consumer needs no `encryption:` of its own, and the provider needs no
`ping_pong_enable`.

### Setpoint limits per mode

ESPHome's `visual: min_temperature` / `max_temperature` is one range for every mode. These optional
options limit what the board sends, per mode (°C, or `64°F` style). With none of them set nothing
changes.

| Option | Applies to |
|---|---|
| `cool_min_temperature`, `cool_max_temperature` | cool and dry |
| `heat_min_temperature`, `heat_max_temperature` | heat |
| `enforce_setpoint_limits_on_status` (default `false`) | see below |

Auto has one setpoint: its limit is the wider of the cool and heat ranges (the lower minimum, the
higher maximum), and a side that either range leaves unset stays unlimited. Fan only and off have no
setpoint and no limit. In a command from Home Assistant, the resulting mode and setpoint are checked
(the requested ones, else the current ones): a setpoint outside the mode's limits is clamped to the
nearest limit, logged at INFO, and Home Assistant's slider is set to what was sent. That also covers
switching to cool while the setpoint is below `cool_min_temperature`. `min` above `max` is a
configuration error; a limit outside `visual` only logs a warning, because Home Assistant can't reach
it. The limits apply to the Normal, HM and TU2C climate (not to Estia's).

Changes made on other remotes (AWSU52, IR) are not fought: the board publishes what the unit reports.
With `enforce_setpoint_limits_on_status: true` it sends one correcting command when the unit's setpoint
is outside the current mode's limits: after the status has been unchanged for 10 s, at most once per
60 s, never while a setting session, a monitor scan or `read_only` is active.

```yaml
climate:
  - platform: toshiba_ab
    visual:
      min_temperature: 10°C        # heat setbacks and the 10 °C hold
    cool_min_temperature: 64°F     # HA can't send 50 °F in cool
    heat_max_temperature: 78°F
```

### Function switches (night operation, energy saving, soft cooling)

With `frame_format: normal` or `hm`, an optional `functions:` block adds the switches the RBC-AWSU52
wired remote has in its function menu. Each is optional and creates a Home Assistant switch. They are
sent as `11/54` frames, like the power command; none of them starts a field-setting session or stops
the units ([frame details](docs/frame_formats.md#function-frames-1154)). Without the block nothing
changes.

```yaml
climate:
  - platform: toshiba_ab
    functions:
      night_operation:
        name: Night Operation
        resend_interval: 5min     # re-send "on" while the switch is on; default: never
      energy_saving: Energy Saving
      soft_cooling: Soft Cooling
      energy_saving_percent:      # read-only sensor, see below
        name: Energy Saving Percent
```

The switches follow every `11/54` frame on the bus, from any remote, ACKed or not. Where the status
reads back the setting, the status wins: on an air handler's status (`<pair> <flags> 00 00
<soft cooling> 76 6E`, the pair `55 55` or, in cool and fan mode, `33 33`) night operation and energy
saving are read from `0x1C` and `0x58`, and soft cooling from `0x1C`. A status is ignored while a
command waits for its ACK and for 3 s after any command, because it can still show the old setting. A
wall head's status has no such block, so there the switches follow frames and your own commands only.
A command that is not acknowledged puts the switch back to what the unit last confirmed. While a setting session runs, switch commands are dropped
with a warning, like Home Assistant's. The switches don't restore their state at boot (a restored "on"
would be sent to the unit); they show unknown until a frame or a command.

Another remote's change is final: an OFF from the AWSU52 turns the switch off and publishes it, and
the `resend_interval` stops until you turn the switch on again. A re-send that is already queued, or
waiting for its ACK, is dropped. An ON seen from another remote restarts the interval. The board logs
the change at DEBUG (`Night operation set OFF by remote 0x40; re-send stopped`). If the status shows
night operation off without any such command, the switch shows it and the re-sends go on.

`energy_saving_percent` only shows the percentage set on the wired remote (`11/07 C2 <percent>`). The
component doesn't offer setting it. It is unknown until the first such frame, and restored from flash
after a reboot.

### Check codes (HM)

With `frame_format: hm`, two optional entities show the indoor unit's check code. Neither is created by
default, and both only listen: the board never asks for the code or clears a fault.

```yaml
climate:
  - platform: toshiba_ab
    frame_format: hm
    fault_code:
      name: "Check Code"     # e.g. E04, or None
    fault_active:
      name: "Fault"
```

Both stay unknown after a boot until the unit says something. If a fault is already present, `fault_active`
turns on and `fault_code` shows `Unknown` until the unit sends the code. An unrecognised code is shown as
`0xNN`. `remote_error` has never matched HM frames; use `fault_code` there. See
[check codes](docs/frame_formats.md#check-codes) for the frames.

### Receive error events (ESP8266)

With hardware UART0 receive (RX on GPIO13, or `hardware_uart_rx_pin`), the UART
checks each received byte for parity and framing errors. Two optional diagnostic
sensors count them:

```yaml
    rx_error_events:
      name: RX Error Events
    rx_error_events_during_tx:
      name: RX Error Events During TX
```

They count **error events, not bytes**: the ESP8266 core keeps one flag, so
several bad bytes close together count once, and parity and framing errors cannot
be told apart. `rx_error_events_during_tx` counts events flagged while the board
was transmitting (at most one per frame sent); `rx_error_events` counts the rest.
Both are totals since boot, published once a minute.

### TX echo mismatches

The AB bus is one wire pair, so the board hears what it sends. An optional
diagnostic sensor counts frames that were not heard back unchanged within 1.5 s:

```yaml
    tx_echo_mismatches:
      name: TX Echo Mismatches
```

It only counts. Nothing is resent or stopped, and transmit timing does not
change. It is a total since boot, published once a minute. A mismatch can mean
another device talked over the frame, or that the board missed the bytes. Check
that your board hears its own frames (raw log `TX` lines followed by the same
bytes as `RX`) before reading anything into it.

### Recommended settings for Toshiba Carrier u-series VRF (UL)

The defaults keep the component's original behaviour for other systems. On a u-series VRF (UL
models), set these explicitly:

```yaml
climate:
  - platform: toshiba_ab
    frame_format: hm
    monitor_temperature_unit: fahrenheit     # default legacy: raw / 2 - 15 °C
    monitor_code_table: vrf_u_series         # default none: TA/TCJ as temperatures, rest raw
    restore_power_after_setting_mode: true   # default false
```

### Send custom raw frames from YAML

The `toshiba_ab.send_raw_frame` action lets ESPHome automations send custom
commands or setup frames that are not exposed by the component's entities.
Use it in a button, script, or automation. Its `id` refers
to the Toshiba climate component, and `frame` is a quoted string of two-digit
hexadecimal bytes separated by colons. `frame` also accepts an ESPHome lambda
that returns a string.

For example, this button requests the current status on **classic TCC-Link**
using remote address `0x40` and indoor-unit address `0x00`. Merge these entries
into your existing configuration, keeping its UART, Wi-Fi, API and OTA settings:

```yaml
climate:
  - platform: toshiba_ab
    name: "Toshiba AC"
    id: toshiba_ac
    frame_format: normal
    remote: 0x40
    master: 0x00

button:
  - platform: template
    name: "Toshiba Request Status"
    on_press:
      - toshiba_ab.send_raw_frame:
          id: toshiba_ac
          frame: "40:00:15:04:08:81:00:00:D8"
```

Here `15` is the request opcode, `08:81:00:00` is the status-request payload,
and `D8` is the XOR checksum of all preceding bytes. The response is visible
in the ESPHome logs; support for decoding a status-request reply depends on
its frame format. For protocol layouts, see the
[frame-format reference](docs/frame_formats.md).

The sender writes the complete frame **exactly as supplied**. Include the
correct checksum/CRC and any protocol wrapper bytes; it does not calculate or
validate them, substitute addresses, or track acknowledgements and retry raw
commands. Frames are queued and sent after the initial 40-second boot block
and the normal bus quiet-time checks.
**Raw-frame actions bypass `read_only`**
You can use this approach to develop, test or implement new commands.
Use the built-in controls for functions the component already supports.

### Inspect traffic with the Toshiba AB debugger

The companion [Toshiba AB traffic debugger](https://github.com/makusets/esphome-toshiba-ab-debugger)
is useful for inspecting bus traffic, diagnosing a connection, and capturing
commands when investigating an unsupported model or feature. It collects raw
UART bytes, including bytes that the main component's protocol parser might reject.
UART errors and lost captures are also reported.

Use the debugger's [setup configuration](https://github.com/makusets/esphome-toshiba-ab-debugger#setup)
as a separate firmware configuration on the AB interface board. It owns
hardware UART0, so replace the normal component configuration rather than
adding it alongside the climate component, and remove the previous `uart:`
section. Its example uses RX GPIO13, 2400 baud, even parity and a `20ms`
`frame_gap`; select the parity if known and adjust the gap if captures split
frames or combine separate frames. The component tests the UART connection on
startup and a diagnostic sensor reports the results.
Keep `logger.baud_rate: 0` so serial logging does not take over the bus UART.
Follow this repository's [hardware and connection guide](docs/hardware.md)

To investigate a feature, capture a baseline, change one setting on the wired
remote, and note the action and time. Save the surrounding command, ACK and
status frames, including the change back to the original setting. When
reporting an issue, attach the log file and include the unit/controller models,
board revision, UART settings and debugger configuration. These captures help
identify both the command to send and the status bits that confirm it worked.

### Log raw bus frames

The component can log every frame **exactly as it was on the wire**, before
it is converted to the internal TCC-Link layout, together with the bytes the
board sends. These lines use their own log tag, `tcc_link.raw`, at VERBOSE
level, so you can switch them on and off at runtime without the rest of the
VERBOSE output. This is meant for protocol work, such as comparing frames
before and after a change at the remote, and not for leaving on all the time.

The lines are compiled in only when the firmware is built with
`level: VERBOSE`. Start at DEBUG with the raw tag on:

```yaml
logger:
  baud_rate: 0
  level: VERBOSE        # compile VERBOSE lines in
  initial_level: DEBUG  # but show only DEBUG and above by default...
  logs:
    tcc_link.raw: VERBOSE  # ...plus the raw frame lines
```

A tag's level replaces the overall level for that tag, so with the
configuration above the raw lines are the only VERBOSE output. To switch at
runtime, use `logger.set_level` with `tag:`. For example:

```yaml
button:
  - platform: template
    name: "Raw frame log on"
    on_press:
      - logger.set_level:
          level: VERBOSE
          tag: tcc_link.raw
  - platform: template
    name: "Raw frame log off"
    on_press:
      - logger.set_level:
          level: DEBUG
          tag: tcc_link.raw
```

For all VERBOSE output, also run `logger.set_level: VERBOSE` without `tag:`.
That does not change a tag that has its own level, so set the raw tag
separately as well.

Illustrative output (HM; the logger prefix is shown on the first line only):

```text
[V][tcc_link.raw:3618]: RX hm     n=13 crc=ok  gap=812ms A0 00 10 07 00 08 00 00 FE 00 8A 75 05
RX hm     n=39 crc=ok  gap=57ms A0 00 58 21 00 08 00 00 FE 00 81 35 44 00 00 6A 72 E9 00 55 55 40 00 00 00 76 6E 55 00 00 00 00 00 01 00 00 00 53 B1
RX hm     discard(idle) n=1 gap=230ms 05
TX hm     n=13 gap=640ms 40 03 17 08 08 80 EF 00 2C 08 00 02 1D
RX hm     n=13 crc=ok  echo gap=61ms 40 03 17 08 08 80 EF 00 2C 08 00 02 1D
```

- `RX`/`TX`, then the frame format and `n=`, the frame's length in bytes.
- `crc=ok` or `bad`: the frame's own checksum. On an HM bus that is the
  CRC-16 for frames with the `A0 00` prefix and the classic XOR for frames
  without it (the component drops frames that fail either).
- `echo` marks a received frame that matches the board's own last
  transmission (the component ignores those).
- `gap=` is the time since the previous RX or TX line. It is measured when
  the board handles the frame, so it includes the frame's own transmit time
  (about 4.6 ms per byte at 2400 baud) and is only as precise as the main loop.
- `discard(reason)` lists bytes that did not form a frame: `idle` (partial
  frame when the bus went quiet), `wait` (bytes before the first quiet gap at
  boot), `source` (out-of-range source byte), `header` (source equals
  destination), `length`, `end` (TU2C frame without its closing `A0`),
  `overrun`, `restart` (classic restarted frame), `sync` (bytes before a
  TU2C/A0 prefix) and `timeout` (A0 inter-byte timeout). Consecutive discards
  with the same reason are combined into one line.

Events are queued while bytes are read and logged once per main-loop pass, so
nothing is logged while a frame is being processed. Up to 40 bytes of each
event are kept, which covers real frames; longer ones end in `..+N` (N bytes
not shown). If more than four events arrive in one pass, the extra ones are
counted and reported as `dropped N events (queue full)`.

## Credits and thanks

This project builds on the difficult protocol-decoding and initial hardware work
by [@issalig](https://github.com/issalig) in
[`toshiba_air_cond`](https://github.com/issalig/toshiba_air_cond), and the initial
ESPHome component by [@muxa](https://github.com/muxa) in
[`esphome-tcc-link`](https://github.com/muxa/esphome-tcc-link).

Special thanks to [@7tobias](https://github.com/7tobias) for ESTIA R32 support,
[@JuhaniVu](https://github.com/JuhaniVu) for first-generation/R410A ESTIA support,
[@mtthidoteu](https://github.com/mtthidoteu) for HM support and hardware UART
improvements, and [@yvertman](https://github.com/yvertman) and
[@Dieghito72](https://github.com/Dieghito72) for their contributions to fully
functional TU2C support. Thanks also to every contributor and tester who has
shared hardware findings, models, captures, code and documentation.

## Boards on eBay

If you are after a fully finished product, I usually have some fully assembled boards that I am happy to sell.
Check my listings: [boards on eBay](https://www.ebay.com.au/usr/zaurak_trade)

