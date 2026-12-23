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
    id: toshiba_estia
    frame_format: a0
```

Use [`estia_R32_example.yaml`](estia_R32_example.yaml) for the complete R32 configuration,
including optional demand emulation, sensors and runtime switches.

### Optional R32 DN number entities

A0/R32 service codes ("DN" codes) can be exposed as opt-in Home Assistant
number entities. Only the codes listed in YAML are created, and the component
never scans the DN space. Each entity reads once after boot; periodic refresh
is opt-in via `update_interval` (default `never`).

```yaml
number:
  - platform: toshiba_ab
    toshiba_ab_id: toshiba_estia
    name: "Estia Heating Flow Upper Limit"
    dn: 0x1A
    min_value: 37
    max_value: 65
    step: 1
    # update_interval: 30min  # optional; default never
```

Only these supported writable codes are accepted, with the numeric domain
from the Toshiba service manual DN table:

| DN | Manual description | Range | Signed |
| --- | --- | --- | --- |
| `0x09` | DHW boost target | 40..80 | no |
| `0x1A` | Zone 1 heating upper limit | 37..55/65 | no |
| `0x20` | Normal DHW start | 20..45 | no |
| `0x21` | DHW heat-pump stop temperature | 40..65 | no |
| `0x22` | Outdoor priority crossover | -40..20 | yes |
| `0x25` | Cold-weather DHW compensation | 0..15 | no |
| `0x27` | Heating curve shift | -5..5 | yes |

`0x1A` is model-dependent: the manual gives 55 or 65 as the upper bound.
Other DN codes are available for read-only diagnostics via
`toshiba_ab.read_dn`; the number entity and `toshiba_ab.write_dn` accept only
the codes listed above. Omitted bounds default to the listed limits; the device
can narrow them further. Use whole numbers for the bounds, step and values.

DN identifiers are hexadecimal. Write `dn: 0x20` for DN20; a bare `dn: 20` is
decimal 20, which selects DN `0x14` (the group address). The number entity
rejects that code as not writable. The same rule applies to action lambdas:
return `0x20` for DN20.

The read and write frames use the ESP's current A0 source and master
addresses. A write is never published optimistically and is serialized as one
transaction:

1. A fresh `F5` read obtains the unit's current, maximum and minimum.
2. The value must lie in the intersection of the entity's configured range,
   the manual range above and the unit's fresh device range. If it does not,
   no write frame is sent and the entity republishes the observed value.
3. The write frame is transmitted. Its `00:A1` reply with `00:15` in the
   payload is accepted only after transmission. The ACK contains no DN or value.
4. After the ACK, a fresh readback must match the written byte exactly. That
   readback, not the ACK, is the success criterion.
5. The write is never repeated after its ACK. If readback does not match
   within the bounded retries, the entity publishes the observed value and
   leaves reconciliation to the caller. Before the ACK, one bounded transmit
   retry is allowed. Up to four writes can wait to start; bus and queue waits
   are bounded.
6. A remote-address collision or read-only mode cancels the active transaction
   and every queued write with a failure callback; frames carrying the old
   address are not left behind.

Raw DN requests using the component's own A0 address cannot run alongside
managed DN operations, since their replies carry no transaction identifier.

See the [Toshiba service manual AE0-2101W, §9 DN table](https://www.toshiba-aircon.co.uk/content/dam/public-toshiba/gb/documents/products/air-to-water-heat-pump/r32-estia-split-system/20230414_SM_AE0-2101W_R32_Hydro-_1XWH_M3_T6-9W_60-110-140_EN.pdf#page=162)
for model-specific ranges.

### Diagnostic DN read/write actions

DN codes can be read or written from scripts and Home Assistant services with
the native `toshiba_ab.read_dn` and `toshiba_ab.write_dn` actions. Point an
optional diagnostic text sensor at the action to see the result:

```yaml
text_sensor:
  - platform: template
    name: "Estia DN result"
    id: estia_dn_result
    entity_category: diagnostic

api:
  actions:
    - action: read_dn
      variables:
        code: int
      then:
        - toshiba_ab.read_dn:
            id: toshiba_estia
            code: !lambda 'return code;'
            result: estia_dn_result
    - action: write_dn
      variables:
        code: int
        value: int
      then:
        - toshiba_ab.write_dn:
            id: toshiba_estia
            code: !lambda 'return code;'
            value: !lambda 'return value;'
            result: estia_dn_result
```

The read action accepts any 12-bit code and publishes
`DNxxx = current (raw ..., max ..., min ...)`. Known writable unsigned codes
are shown unsigned; other diagnostic codes keep the signed manual
interpretation (for example DN A1 displays -20 for raw `0xEC`).

The write action accepts a request value in the code's signed or unsigned
range; values outside `-128..255` are rejected before narrowing. The code must
be one of the writable codes in the table above and the value must fit that
code's manual range.
It reports `write queued` or `write rejected` immediately, then publishes the
final `verified`, `not applied`, range failure, timeout or cancellation through
the result sensor. It uses the same fresh range read, TX-tracked ACK and
readback verification as the number entity, and never retries a write after
its ACK. These actions are for one-shot diagnostics and scripts; use the
number entity for codes you control regularly.

### Optional BME280

A BME280 may be connected to the board's I²C header to expose local temperature,
humidity and pressure in ESPHome. ESTIA-specific control and polling do not
require it. Keep the actual BME280 configuration in the appropriate complete
YAML file if you choose to add one.

</details>

## Advanced features and development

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

