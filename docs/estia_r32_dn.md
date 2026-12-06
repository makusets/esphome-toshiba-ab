# ESTIA R32 DN service-code read/write

This documents the A0/R32 service-code ("DN") frames, hardware-verified on an
ESTIA `HWT-1101XWHM3W-E` (R32, `frame_format: a0`). It is a protocol note, not a
new YAML option: the current component only implements DN read/write for
first-generation R410A. The raw frames below can be sent with the existing
`toshiba_ab.send_raw_frame` action.

## Read

Request (source `0x0041`):

```text
A0:00:15:0B:00:00:41:08:00:00:14:F5:<DN_hi>:<DN_lo>:00:<CRC_H>:<CRC_L>
```

Reply (master `0x0800` → remote `0x0041`, dtype `00:14`):

```text
18:0E:00:08:00:00:41:00:14:<DN_hi>:<DN_lo>:<cur>:<max>:<min>:00:00:<CRC_H>:<CRC_L>
```

`cur`, `max` and `min` are signed bytes. `F5` reads the requested code; the
R410A `F1`/`F2` navigation semantics are unchanged but are not needed for a
single read.

Example, DN1A (heating flow upper limit):

```text
request:  A0:00:15:0B:00:00:41:08:00:00:14:F5:00:1A:00:1B:FA
reply:    18:0E:00:08:00:00:41:00:14:00:1A:2D:41:25:00:00:FE:32
```

`0x2D = 45 °C`, `0x41 = 65` (max), `0x25 = 37` (min).

## Write

Request (source `0x0040`):

```text
A0:00:11:0A:00:00:40:08:00:00:15:<DN_hi>:<DN_lo>:<value>:<CRC_H>:<CRC_L>
```

The unit acknowledges the write with:

```text
18:09:00:08:00:00:40:00:A1:00:15:<CRC_H>:<CRC_L>
```

i.e. `ACK/DATA_RESP` master `0x0800` → remote `0x0040`, dtype `00:A1`, payload
`00:15`. Read the code back with the read request above; only treat the write
as successful when the readback matches the requested value.

Example, DN25 (DHW compensation correction factor) 3 → 0:

```text
write:    A0:00:11:0A:00:00:40:08:00:00:15:00:25:00:B9:91
ack:      18:09:00:08:00:00:40:00:A1:00:15:35:4E
readback: 18:0E:00:08:00:00:41:00:14:00:25:00:0F:00:00:00:9A:FD
```

## Hardware-verified sequence

Each write was done one at a time; the before value was read first, then the
write, then the readback.

| DN | Before | Write | Readback | Result |
|---|---:|---|---:|---|
| 25 | 3 | `A0:00:11:0A:00:00:40:08:00:00:15:00:25:03:8B:0A` | 3 | no-op, ACK + readback |
| 21 | 52 | `A0:00:11:0A:00:00:40:08:00:00:15:00:21:3C:25:1E` | 60 | ACK + readback |
| 25 | 3 | `A0:00:11:0A:00:00:40:08:00:00:15:00:25:00:B9:91` | 0 | ACK + readback |
| 09 | 75 | `A0:00:11:0A:00:00:40:08:00:00:15:00:09:3C:C8:ED` | 60 | ACK + readback |

Readback frames:

```text
DN25 no-op:  18:0E:00:08:00:00:41:00:14:00:25:03:0F:00:00:00:87:31
DN21 before: 18:0E:00:08:00:00:41:00:14:00:21:34:41:28:00:00:0E:9C
DN21 after:  18:0E:00:08:00:00:41:00:14:00:21:3C:41:28:00:00:54:BC
DN25 after:  18:0E:00:08:00:00:41:00:14:00:25:00:0F:00:00:00:9A:FD
DN09 before: 18:0E:00:08:00:00:41:00:14:00:09:4B:50:28:00:00:0A:B1
DN09 after:  18:0E:00:08:00:00:41:00:14:00:09:3C:50:28:00:00:2F:9E
```

The read query also matched 19 manually read codes exactly, including
`A1 = -20` as signed `0xEC`:

```text
18:0E:00:08:00:00:41:00:14:00:A1:EC:EC:E2:00:00:FE:7B
```

## Example ESPHome buttons

The `send_raw_frame` action can send either frame. The readback is visible in
the ESPHome log; a dedicated parsed sensor is left to a follow-up component
change.

```yaml
button:
  - platform: template
    name: "Read DN1A"
    on_press:
      - toshiba_ab.send_raw_frame:
          id: toshiba_estia
          frame: "A0:00:15:0B:00:00:41:08:00:00:14:F5:00:1A:00:1B:FA"

  - platform: template
    name: "Read DN25"
    on_press:
      - toshiba_ab.send_raw_frame:
          id: toshiba_estia
          frame: "A0:00:15:0B:00:00:41:08:00:00:14:F5:00:25:00:2E:90"
```

## Safety

- Test with a **no-op write first** (write the current value), then read it
  back. A readback that matches the current value is not proof the write was
  accepted; the ACK is. Change one code at a time.
- Use one outstanding query, a 10 s timeout, and bind replies to
  source/destination/code.
- DN `6BC`, `6BD` and `6D2` are safety-critical: verify only, never write.
- The DN menu on the wired remote stops the unit while it is open; a raw
  write may cause a brief transient. Do not write while the unit is in a
  critical defrost/legionella phase.
- This note documents raw frames only. A guarded read/write helper with
  ACK/readback and restore-on-mismatch is the recommended component change.
