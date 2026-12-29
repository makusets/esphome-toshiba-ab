# Reader regression checks

These checks exercise the component's actual `DataFrameReader` with clean,
zero-prefixed, back-to-back, and invalid-CRC PING frames, plus the option that
allows equal source and destination addresses.

Generate an ESPHome host build using this repository's local component, then
run from the repository root (replace the include path with that build's `src`
directory):

```sh
mkdir -p work
g++ -std=c++20 -DUSE_HOST -DESPHOME_LOG_LEVEL=0 \
  -I. -I/path/to/host-build/src tests/test_reader_resync.cpp \
  -o work/test_reader_resync
work/test_reader_resync
```

Keep assertions enabled (do not define `NDEBUG`). No hardware is needed.

`tests/test_reader_hm.cpp` builds the same way. It replays captured HM wire
frames (issue #323) and checks the two-byte CRC-16/MCRF4XX trailer on
`A0:00`-wrapped frames: single and back-to-back frames, a status frame
following a remote frame with and without idle gaps, a flipped bit, a truncated
frame, the canonical layout, and unwrapped frames keeping the one-byte trailer.

The host integration suite also verifies the pre-keep-alive transmit hold-off
for Normal, HM, TU2C, first-generation ESTIA and A0. Checks cover the 4.5-second
boundary, late/missing keep-alives, clock rollover and timestamp zero, source and
checksum rejection (HM via its wire CRC-16 trailer), independent status traffic,
queued/raw frames, sensor-query deferral, command retries and post-RX silence.

Command ACK checks send a `0x11` command through the queue and confirm that both
the two-byte `80 A1` and four-byte `80 A1 00 4C` replies complete it.

## Estia R32 telemetry

Generate a host source tree and run the integration checks with ESPHome 2026.9.1
and a C++20 compiler:

```sh
esphome compile --only-generate tests/estia_host.yaml
python3 tests/run_estia_telemetry.py work/estia-host/src
```

Checks cover temperature conversions, STATUS and event offsets, missing sensors,
truncated payloads, extra E8 values, zone traits, zone-only setback feedback,
and the CRC-validated receive path. The host GPIO shims replace only the existing board
setup calls; decoding and ESPHome sensor/climate publishing use production code.

Zone control checks verify CRC-valid outgoing frames, full 7–65 °C targets with
20–40 °C visuals, read-only mode, Automatik suppression, late ACK handling and
Zone-2-only mode/power sequencing. The runner uses GCC's `-fno-access-control`
only for tests to inspect the production send queue. The host shim also defines
the ESP8266 Arduino `word(...)` macro to catch naming collisions.

Configuration/default/visual override checks:

```sh
python3 tests/test_estia_config.py
esphome compile tests/estia_esp8266.yaml
```

GitHub Actions runs these checks and the ESP8266 build for pull requests.

A0 demand checks verify unknown startup without zero heartbeats, master-echo and
interface payload offsets, CRC/length/address/range rejection, retained AI2/AI3
channels, explicit zero, pending-command protection, startup silence, read-only
decoding, enable/disable behavior and isolation from the other protocols.
The restored-slider check uses ESPHome's actual template-number setup and
preferences to verify startup forwarding of saved 6 and 0 without a master echo,
rejection of invalid stored values, later slider changes, and startup hold-off.
Preferences are isolated in the test runner's temporary directory.

Custom preset API compatibility checks (legacy traits API, current entity API,
and transitional releases exposing both):

```sh
g++ -std=c++17 -Wall -Wextra -Werror -I. tests/test_climate_compat.cpp -o /tmp/test_climate_compat
/tmp/test_climate_compat
```

First-generation fault checks replay captured A01/F23/E09/clear broadcasts,
verify checksum/source/destination/length rejection, independent remote status,
no-fault boot defaults and unknown timeout/reconnection behavior. Startup/recovery
refresh checks verify a single captured query with the selected controller address,
boot/master/timing/address guards, read-only deferral, no periodic retries, actual
reply-driven state updates and isolation from other protocols. Configuration checks verify both default diagnostic entities
on R410A only, including naming overrides. The first-generation ESP8266 fixture
includes the native API to compile unknown-state notifications.

The host suite also checks first-generation DN read/write frames, query
serialization, timeout recovery, reply checksums/addresses/codes, signed curve
shift values and read-only/boot guards. A0/R32 checks cover the F5 read
request, reply matching by source/destination/code, signed raw values and read
timeouts before or after transmission. The write transaction checks use a
recording fake UART and cover the fresh range read, wrong pre-TX ACK, write
tracking only after actual TX, ACK then fresh readback, a device maximum that
narrows the configured range, observed mismatch followed by a readback
timeout, bounded queue/bus waits, late ACK before retry, raw DN request
isolation, signed DN27 -5..5 and DN22 -40..20, the number entity
publishing only the verified value, an ordinary A0 command in flight, and
address collisions that cancel an unsent read or an active range read. Invalid
manual ranges, unsupported writable codes and the finite four-write queue are
checked directly. The native `read_dn` / `write_dn` action checks include
their diagnostic result text sensor, wrapped/negative codes before narrowing,
and decimal 20 selecting DN 0x14. Configuration checks cover the optional
`curve_shift` entity, every supported `number` DN code and manual range,
signed/unsigned mismatch rejection, the decimal-20 regression, the native
action codegen and their frame-format rules. Compile its ESP8266 path with:

```sh
esphome compile tests/estia_curve_esp8266.yaml
```

First-generation status temperature checks replay the 18-byte `0x15` status
layout from issue #242. They cover byte-13 Zone 1 readings when byte 14 is empty,
byte-14 precedence when populated, empty temperature slots, absent DHW sensors,
short status frames and checksum rejection. Byte-14 compatibility is tested at
the same length; the leading `0x15` includes three framing bytes stripped by the reader.

First-generation setpoint checks replay the accepted 20°C cooling command and
exercise Cool 7–25°C, unchanged Heat 20–65°C, full companion bytes and checksums,
both remote addresses, pending/explicit modes, selected mode while Off, running
Auto and retained Auto while Off,
invalid values, read-only mode and startup transmission guards. See
[the setpoint reference](../docs/estia_first_gen_setpoints.md) for provenance and
hardware-validation limits.
First-generation DHW demand checks cross all four Auto/DHW-enable combinations
with Zone 1 enable and both heating-activity bits through the CRC-validated
receive path. DHW reports its own enable; Zone 1 Auto and both temperature
targets remain independent. These logical states do not establish physical
heating or compressor operation.
First-generation mode checks replay the Series 5 DHW-availability status bit
with both captured status lengths. They verify Heat/Cool/Auto command bytes,
independence from DHW On/Off, startup deferral and cancellation, live status
updates, malformed/wrong-source rejection, and read-only/boot send guards.

## ESP8266 software TX selection

```sh
python3 tests/test_software_tx_config.py
```

These real ESPHome codegen checks cover the GPIO12 / hardware-RX split, automatic
and explicit hardware RX, EVEN/NONE/ODD parity, pin inversion and exclusion of
hardware TX, legacy GPIO10 TX and configurations without component-owned hardware RX. The existing
ESP8266 fixtures compile the bundled EspSoftwareSerial backend, and host tests
continue to exercise frame bytes, bus guards and retries across all protocols.
Physical bit timing and long-term watchdog stability require hardware testing.
