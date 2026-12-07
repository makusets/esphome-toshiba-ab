# ESTIA R32 DN service-code read/write

This documents the A0/R32 service-code ("DN") frames, hardware-verified on an
ESTIA `HWT-1101XWHM3W-E` (R32, `frame_format: a0`). The component exposes a
read helper, a write helper and opt-in `number` entities for explicitly
configured codes (implementation in #312). The raw frames below can also be
sent with the existing `toshiba_ab.send_raw_frame` action.

Read and write use the ESP's current A0 source and master addresses. The source
values in the captures below (`0x0041` for reads, `0x0040` for writes) came from
different controllers; a single ESP can use its own assigned source for both.
Hardware testing on 2026-12-07 used the component's auto-selected source
`0x0041` for both directions; the unit acknowledged the write and answered the
reads.

The `A0:00` prefix is shown on requests; on the wire every A0 frame starts with
it. The reply and ACK lines below omit it for readability.

## Read

Request (source `0x0041` in this capture):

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

Example, DN1A (heating flow upper limit), read from source `0x0041`:

```text
request:  A0:00:15:0B:00:00:41:08:00:00:14:F5:00:1A:00:1B:FA
reply:    18:0E:00:08:00:00:41:00:14:00:1A:2D:41:25:00:00:FE:32
```

`0x2D = 45 °C`, `0x41 = 65` (max), `0x25 = 37` (min).

The same read from the ESP's default source `0x0040` uses this CRC:

```text
A0:00:15:0B:00:00:40:08:00:00:14:F5:00:1A:00:56:07
```

## Write

Request (source `0x0040` in this capture):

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

## ESPHome number entities

Expose only the codes you actually need. No entity is created for a code that
is not listed, and the component does not scan the DN space. The default
`update_interval: never` reads once after boot and again after a write; set an
interval only if you want periodic refresh.

```yaml
climate:
  - platform: toshiba_ab
    name: "Toshiba Estia"
    id: toshiba_estia
    frame_format: a0

number:
  - platform: toshiba_ab
    toshiba_ab_id: toshiba_estia
    name: "Heating flow upper limit"
    dn: 0x1A
    min_value: 20
    max_value: 65
    step: 1
    # update_interval: 30min  # optional; default never
```

A negative `min_value` makes the entity interpret the raw byte as signed; use
that for curve-shift-style codes. A write is not published optimistically: the
component reads the value back and publishes the unit's actual value. Codes
`6BC`, `6BD` and `6D2` are rejected by configuration because they are
safety-critical.

### Diagnostic read/write actions

For arbitrary codes and one-shot scripts, use the native
`toshiba_ab.read_dn` and `toshiba_ab.write_dn` actions. An optional diagnostic
text sensor receives the result; without it the result is only logged. These
actions are also the right building blocks for Home Assistant services:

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

The read action publishes `DNxxx = current (raw ..., max ..., min ...)`. The
write action accepts `-128..255`, so negative signed values can be passed as
their signed number and are written as two's complement. It reports whether the
frame was queued or rejected; it does not wait for the ACK. Follow it with a
read when you need verification. Writes still go through the helper's range and
safety-critical-code checks.

## Raw debugging

The `toshiba_ab.send_raw_frame` action can send either frame exactly as
supplied. The readback is visible in the ESPHome log. Use this for protocol
investigation, not as a normal Home Assistant control path.

```yaml
button:
  - platform: template
    name: "Read DN1A"
    on_press:
      - toshiba_ab.send_raw_frame:
          id: toshiba_estia
          frame: "A0:00:15:0B:00:00:40:08:00:00:14:F5:00:1A:00:56:07"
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
- A guarded read/write helper with ACK/readback is the recommended component
  path; the number entity and actions above implement it.
