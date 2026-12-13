# Estia First-Generation (R410A) Protocol Frame Reference

## Overview

The **Estia first-generation protocol** (also called "Estia TU2C" in this codebase) is used by older Toshiba Estia R410A heat pumps. It uses a wrapped TU2C-style frame format with a simple 8-bit checksum.

ESPHome options and setup are documented in the
[configuration guide](estia_first_gen_configuration.md).

**Key Characteristics:**
- **UART**: 2400 baud, 8N1 (NO parity)
- **Frame wrapping**: `F0:F0:[frame]:CRC:A0`
- **Checksum**: Simple 8-bit sum of frame bytes (modulo 256)
- **Master address**: 0x70 (default, auto-detectable)
- **Remote address range**: 0x60–0x69 (10 possible remotes)

---

## Frame Structure

All first-generation Estia frames follow this basic layout:

```
[0]            - Total frame length (includes all bytes from [0] to [3+payload+checksum])
[1]            - Source address
[2]            - Destination address
[3]            - Payload marker (usually 0xE0 for commands/status, 0x80 for sensor queries)
[4]            - Opcode/sub-command identifier
[5]            - Sub-opcode or data
[6..N-1]       - Payload data
[N-1]          - Checksum (8-bit sum of bytes [0..N-2])
```

**Checksum Calculation:**
```
checksum = (sum of all bytes from [0] to [N-2]) & 0xFF
```

---

## Frame Types

Frames are identified by examining specific byte positions: typically **[3]**, **[4]**, and **[5]** contain the frame signature.

### Master-Originated Frames

#### 1. **Master Status (0xE0 marker)**
**Signature**: `raw[3] == 0xE0 && raw[5] == 0x31`  
**Length**: ≥ 12 bytes  
**Meaning**: Master reports current operating state including temperatures and flags

**Frame layout:**
```
[0]         - Frame length (0x11 short announcement or 0x15 full status)
[1]         - Source: master address (0x70, or auto-detected)
[2]         - Destination address (remote address, e.g., 0x60)
[3]         - 0xE0 (status marker)
[4]         - 0xC0 announcement or 0xA0 status reply
[5]         - 0x31 (status signature)
[6]         - Operation flags: bit[0]=Zone1 active, bit[1]=DHW active,
              bit[2]=test mode, bits[5..6]=Cool (0x20) / Heat (0x40), bit[7]=DHW available
[7]         - Feature flags: bit[2]=Auto, bit[3]=frost protection, bit[4]=silent,
              bit[5]=night setback enabled, bit[6]=DHW boost, bit[7]=antibacteria enabled
[8]         - Activity flags: bit[0]=heating resistor, bit[1]=heating/cooling compressor,
              bit[2]=DHW resistor, bit[3]=DHW compressor, bit[4]=water pump,
              bit[7]=heating external booster
[9]         - DHW setpoint temperature (encoded as: °C = value/2 - 16)
[10]        - Zone 1 setpoint temperature
[11]        - Uninterpreted
[12]        - DHW water temperature in full 0x15 status (zero means no DHW sensor)
[13..14]    - Zone 1 water temperature slots in full 0x15 status;
              the decoder uses populated byte 14, otherwise byte 13 (°C = value/2 - 16)
... [N-1]   - Checksum
```

**Auto-detected master**: If `master_address_auto_` is enabled and this frame signature appears, the source address is recorded as the master.

The following operation/output flags are independent of the Zone 1 and DHW
operation flags in byte 6 and appear in both short `0x11` and full `0x15` master
status frames. They describe controller-reported status, not independent physical
feedback.

| Byte | Mask | Controller indication |
| --- | --- | --- |
| 8 | `0x10` | Internal pump 1 or expansion pump 2 |
| 8 | `0x02` | Heating/cooling compressor |
| 8 | `0x01` | Heating resistor inside the hydro unit |
| 8 | `0x08` | DHW compressor |
| 8 | `0x04` | DHW cylinder resistor |
| 8 | `0x80` | Heating external booster, including an auxiliary boiler |
| 6 | `0x04` | Test Mode / Floor Drying wrench indication |

The water-pump status bit can remain set during circulation after heating/cooling
is disabled. The heating/cooling compressor bit applies in both Heat and Cool.

### Backup heater command during defrost/recovery

`raw[8] bit0` is the hydrobox controller's backup-heating-resistor **command** flag,
not a measurement of heater current. Per the Toshiba Series 5 Hydro Unit Installation
Manual, function (30) *Backup heater energization control during defrosting* (Hydro FC
`B9`, default `β = 0 K`) commands the internal backup heater ON during defrost when
`THO` drops about 2 K below `TSC_F - β`, and holds it through recovery until the water
temperature recovers. The flag therefore also asserts when the backup-heater circuit is
off, unmetered or tripped, and it stays `0` through defrosts that do not call the
heater. Do not use it as a defrost indicator.

The `0xF0`-`0xF7` accumulation counters are in **100-hour units** (raw `6` = 600 h),
not 1/100 h. On a first-generation unit the microcomputer counter increased by 16 raw
units over ~1,599 h (8 October → 13 December), i.e. one unit per 100 h.

Byte 7 masks `0x20` (Night Setback) and `0x80` (Antibacteria) report retained
programme settings that can remain enabled between operating periods. The
Night Setback icon needs heating/cooling selected; the Antibacteria icon needs
DHW selected. The underlying flags can remain set while their icons are hidden.

---

#### 2. **Master Keepalive**
**Signature**: `len == 0x0A && raw[5] == 0x3A`  
**Meaning**: Periodic heartbeat from master confirming it is alive

**Frame layout:**
```
[0]         - Frame length: 0x0A
[1]         - Source: master address (0x70, or auto-detected)
[2]         - Destination (remote address, e.g., 0x60)
[3..4]      - (data)
[5]         - 0x3A (keepalive signature)
... [N-1]   - Checksum
```

This frame resets the "master alive" timeout and confirms connection.

---

#### 3. **Master Sensor/Data Response**
**Signature**: `raw[4] == 0x80 && raw[5] == 0x5C`  
**Meaning**: Response to a sensor query from the remote; contains requested sensor value

**Frame layout:**
```
[0]         - Frame length
[1]         - Source: master address (0x70, or auto-detected)
[2]         - Destination (remote address)
[3]         - (marker)
[4]         - 0x80 (response marker)
[5]         - 0x5C (sensor data signature)
[6]         - High byte of 16-bit sensor value
[7]         - Low byte of 16-bit sensor value
[8]         - (optional additional data)
... [N-1]   - Checksum
```

The 16-bit value at [6:7] is used directly or scaled according to the query type.

---

#### 4. **Master Sensor Unavailable**
**Signature**: `raw[4] == 0x80 && raw[5] == 0xA2`  
**Meaning**: Sensor requested is not available or not supported

Clears the outstanding sensor query flag.

---

### Remote-Originated Frames

#### 5. **Remote Command (Generic)**
**Signature**: `raw[3] == 0xE0 && raw[4] == 0x01 && raw[5] == 0x21`  
**Meaning**: Remote control command

Common sub-commands at [6]:
- `0x03` – Zone 1 on
- `0x0A` – Zone 1 off
- `0x0C` – DHW (domestic hot water) on
- `0x08` – DHW off
- `0x01` – Auto mode on
- `0x00` – Auto mode off

---

#### 6. **Remote Setpoint Change Command**
**Signature**: `raw[3] == 0xE0 && raw[4] == 0x01 && raw[5] == 0x23`  
**Meaning**: Remote requests temperature setpoint change

**Frame layout:**
```
[0]         - Frame length
[1]         - Source: remote address (0x60–0x69)
[2]         - Destination: master (0x70)
[3]         - 0xE0 (command marker)
[4]         - 0x01 (command type)
[5]         - 0x23 (setpoint change signature)
[6]         - (reserved)
[7]         - (reserved)
[8]         - (reserved)
[9]         - 0xA0 (setpoint marker)
[10]        - Target temperature (encoded as: °C = value/2 - 16)
... [N-1]   - Checksum
```

---

#### 7. **Remote Status**
**Signature**: `raw[3] == 0xE0 && raw[5] == 0x31`  
**Meaning**: Remote reports its own status; `raw[6] == 0x00` means OK.

The Header controller at `0x60` sends the following approximately every 30 seconds:

```
0B:60:70:E0:61:31:00:4D
```

The master responds with a full `E0:A0:31` status broadcast. The Second controller
was observed sending PINGs without this status announcement. Whether another
source address can satisfy the master's Header communication requirement is
unverified.

Both Header and Second controllers also send a PING approximately every 30 seconds:

```
0F:60:70:E0:41:0C:81:00:00:48:00:D5
0F:61:70:E0:41:0C:81:00:00:48:00:D6
```

The master acknowledges a PING with `E0:80:0C` addressed to its sender.

The component sends PINGs at `ping_interval` from its selected remote address,
and adds the status-OK announcement only at `0x60`. Both wait for startup silence
and master-address confirmation. `ping: false` or `read_only: true` disables both.
After automatic collision recovery moves the component away from `0x60`, PINGs
continue from the new address and Header status announcements stop. The Header
startup queries are not implemented.

---

#### 8. **Remote Sensor/Data Query**
**Signature**: `len == 0x0C && raw[4] == 0x41 && raw[5] == 0x5C`  
**Meaning**: Remote requests sensor data from master

**Frame layout:**
```
[0]         - Frame length: 0x0C
[1]         - Source: remote address (0x60–0x69)
[2]         - Destination: master (0x70)
[3]         - (marker)
[4]         - 0x41 (query marker)
[5]         - 0x5C (data request signature)
[6]         - Sensor/data ID to query (e.g., 0xEF for DHW current temperature)
... [N-1]   - Checksum
```

---

#### 9. **Remote Timer Read Query**
**Signature**: `raw[3] == 0xE0 && raw[4] == 0x41 && raw[5] == 0x5C`  
**Meaning**: Remote queries operating hour counters or timer information

---

#### 10. **Feature Control Commands**

Frost Protection, Night Setback and Silent Mode use `E0:01:24` commands:

| Feature | On / Off after `E0:01:24` | Status byte 7 mask |
| --- | --- | --- |
| Frost Protection | `02:02` / `02:00` | `0x08` |
| Night Setback | `88:08` / `88:00` | `0x20` |
| Silent Mode | `04:04` / `04:00` | `0x10` |

Each command pair had matching short/full master statuses and observed icons.
These commands change only their feature: they do not also turn heating On,
change the selected Heat/Cool mode, or rewrite its setpoint.

---

## Address Space

| Address Range | Meaning | Default | Notes |
|---|---|---|---|
| 0x70 | Master (indoor unit) | 0x70 | Can auto-detect from status frames |
| 0x60–0x69 | Remotes | 0x60 (default for first remote) | Up to 10 remotes supported; collision avoidance increments address |

**Auto-detection Rules:**
- If no master address is set and a status frame (0xE0:0x31) is received, the source becomes the master
- If a remote address collides with outgoing commands, the remote address is auto-incremented up to 0x69
- Once confirmed, addresses persist across frames

---

## Temperature Encoding

Throughout the first-generation Estia protocol, temperatures are encoded as:

```
value = (°C + 16) × 2

Decoding:
°C = value / 2 - 16

Examples:
  20°C  = (20 + 16) × 2 = 0x48 (72)
  22.5°C = (22.5 + 16) × 2 = 0x4D (77)
  0°C   = (0 + 16) × 2 = 0x20 (32)
  -10°C = (-10 + 16) × 2 = 0x0C (12)
```

---

## Checksum Validation

Before processing any frame, always validate the checksum:

```cpp
uint8_t calculated = (sum of bytes [0..N-2]) & 0xFF;
uint8_t received = raw[N-1];

if (calculated != received) {
  // CRC fail — discard frame
  return;
}
```

---

## Protocol Behavior

### Initialization & Auto-Detection

When `master_address_auto_` is enabled:

1. Component watches for incoming frames
2. On receipt of a master-status frame (0xE0:0x31), the source address is recorded as the master
3. Keepalive frames (0xE0:0x3A) with matching keepalive signature confirm master identity
4. **Remote address auto-detect**: If a received remote ping has `src == remote_address_` and `remote_address_auto_` is true, the next address up to `0x69` is chosen (collision avoidance)

### Master Alive Timeout

- On **any** frame from master, timestamp `last_master_alive_millis_` is updated
- After `LAST_ALIVE_TIMEOUT_MILLIS` (~16s) with no master frame, component reports disconnected
- Connected binary sensor is updated accordingly

### Sensor Queries

1. Component sends a query: `raw[4]==0x41, raw[5]==0x5C, raw[6]=sensor_id`
2. Master responds with sensor data (0x80:0x5C) or "unavailable" (0x80:0xA2)
3. Query is marked complete; next polled sensor can be queried
4. If no response within timeout (~2.5s), query is abandoned

---

### Silent Mode controller behaviour

The active Silent Mode flag in status byte 7 (`0x10`) is separate from the
physical remote's local enable (FC09) and start/end hours (FC0A/0B). Those FC
numbers belong to the remote controller; the hydro unit uses the same numbers
for different settings.

With FC09 = 0, the physical remote in Header mode was observed responding to an
active Silent Mode flag with `E0:01:24:04:00`, which clears it. With FC09 = 1,
externally issued On/Off commands were accepted without this cancellation,
including outside the local
schedule window. A physical remote in Second mode did not cancel those commands.

Enabling the local setting on the physical remote in Header mode inside an
already-started window sent no On command, even with the compressor running.
At the next configured start boundary it sent `E0:01:24:04:04`, the master set
`0x10`, and the Zzz icon
appeared. The exact scheduled stop-boundary timing has not been verified.

---

## Known Sensor Query IDs

| Sensor ID | Description | Notes |
|-----------|-------------|-------|
| 0xEF      | DHW current temperature | Common request for hot water status |
| 0x0A      | (TBD) | Estia first-gen specific |
| (others)  | Zone setpoints, outdoor temp, etc. | Depends on unit configuration |

---

## Common Frame Examples

### Status Update from Master
```
13:70:60:E0:00:31:81:A0:84:4D:48:00:48:48:CC
```
- Length: 13 (19 bytes)
- Source: 70 (master)
- Dest: 60 (remote)
- Status marker: E0, signature: 31
- Byte[6] = 81: Zone1 active (bit 0), DHW active (bit 1)
- Byte[7] = A0: Auto-mode and heating flags
- Byte[8] = 84: Hot water heating flags
- Byte[9] = 4D: DHW setpoint = 4D/2 - 16 = 22.5°C
- Byte[10] = 48: Zone 1 setpoint = 48/2 - 16 = 20°C
- Byte[11] = 00: Padding
- Byte[12] = 48: Zone 1 water temp = 48/2 - 16 = 20°C
- Checksum: CC

---

### DHW On Command from Remote
```
0B:60:70:E0:01:21:0C:00:00:00:E8
```
- Length: 0B (11 bytes)
- Source: 60 (remote)
- Dest: 70 (master)
- Signature: E0:01:21 (remote command)
- Byte[6] = 0C: DHW on command
- Bytes[7-10]: Padding
- Checksum: E8

---

### DHW Off Command from Remote
```
0B:60:70:E0:01:21:08:00:00:00:E4
```
- Length: 0B (11 bytes)
- Source: 60 (remote)
- Dest: 70 (master)
- Signature: E0:01:21 (remote command)
- Byte[6] = 08: DHW off command
- Checksum: E4

---

### Setpoint Change Command (22.5°C)
```
0F:60:70:E0:01:23:00:00:00:A0:4D:00:00:00:C5
```
- Length: 0F (15 bytes)
- Source: 60 (remote)
- Dest: 70 (master)
- Signature: E0:01:23 (setpoint change)
- Byte[6-8]: Reserved (00:00:00)
- Byte[9] = A0: Setpoint marker
- Byte[10] = 4D: Target temp = 4D/2 - 16 = 22.5°C
- Checksum: C5

---

### Sensor Query (DHW Current Temperature)
```
0C:60:70:E0:41:5C:EF:00:00:00:5F
```
- Length: 0C (12 bytes)
- Source: 60 (remote)
- Dest: 70 (master)
- Signature: E0:41:5C (sensor query)
- Byte[6] = EF: Query sensor ID (DHW current temperature)
- Bytes[7-9]: Padding/reserved
- Checksum: 5F

---

### Master Sensor Response
```
0A:70:60:80:80:5C:00:42:00:6C
```
- Length: 0A (10 bytes)
- Source: 70 (master)
- Dest: 60 (remote)
- Signature: 80:80:5C (sensor response)
- Bytes[6-7] = 00:42: 16-bit value = 0x0042 = 66 (encoded temperature ≈ 17°C)
- Byte[8]: Padding
- Checksum: 6C

Decoded temperature: 66/2 - 16 = 33 - 16 = 17°C

---

### Master Keepalive
```
0A:70:60:00:00:3A:00:00:00:F0
```
- Length: 0A (10 bytes)
- Source: 70 (master)
- Dest: 60 (remote)
- Signature: 3A (keepalive)
- Bytes[3-4]: Data (00:00)
- Bytes[7-9]: Padding
- Checksum: F0

---

### Sensor Not Available Response
```
0A:70:60:80:80:A2:00:00:00:8C
```
- Length: 0A (10 bytes)
- Source: 70 (master)
- Dest: 60 (remote)
- Signature: 80:80:A2 (sensor not available)
- Bytes[6-9]: Data/padding
- Checksum: 8C

---

## Error Handling

### Checksum Failures

- Log frame with error detail
- Discard frame
- Continue listening for next frame

### Invalid Lengths

- If `frame->raw[0] < 7` or too large: skip
- If calculated `raw_len` exceeds buffer: return

### Auto-Detection Collisions

- If a received remote ping source matches current remote address and `remote_address_auto_` is true, increment remote address
- Report collision in logs

### Timeouts

- Sensor query timeout (default ~2.5s): clear outstanding flag, allow next query
- Master alive timeout (default ~16s): report disconnected state

---

## Debugging & Logging

Key logging points in the code:

1. **Frame label**: Shows frame type identification (Master Keepalive, Remote Command, etc.)
2. **Raw checksum output**: Helps verify protocol understanding
3. **Sensor query tracking**: Logs sensor ID and raw value for each response
4. **Address auto-detection**: Logs master/remote addresses when discovered

Enable `DEBUG` log level on the `TAG` to see all frame details.

---

## References

- [Controller manuals](estia_first_gen_configuration.md#manuals) — programme settings and controller roles
- Source: `components/toshiba_ab/toshiba_ab.cpp` — `process_received_data_estia_first_gen_()` (line 3264)
- Frame building: `toshiba_ab.cpp` — `make_estia_first_gen_frame()` (line 3203)
- Commands: `send_estia_first_gen_*()` family of functions
- Header constants: `components/toshiba_ab/toshiba_ab.h` (lines 29–31)

---

## Appendix: Byte-by-Byte Identification Quick Reference

| Byte Position | Value Range | Meaning |
|---|---|---|
| [0] | 07–20 | Frame length |
| [1] | 70 | Master address (fixed, or auto-detected) |
| [1] | 60–69 | Remote address range |
| [3] | E0 | Command/status marker |
| [3] | 80 | Data/response marker |
| [4] | 01 | Command type |
| [4] | 41 | Query/request type |
| [4] | 80 | Data response |
| [5] | 21 | Generic command |
| [5] | 23 | Setpoint change command |
| [5] | 31 | Status frame |
| [5] | 3A | Keepalive signature |
| [5] | 5C | Sensor data/query |
| [5] | A2 | Sensor not available |
