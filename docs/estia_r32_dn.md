# ESTIA R32 DN service-code read/write

This documents the A0/R32 service-code ("DN") frames, hardware-verified on an
ESTIA `HWT-1101XWHM3W-E` (R32, `frame_format: a0`). The initial captures use
source `0x0041` for reads and `0x0040` for writes. In a separate test on
2026-12-07, the unit ACKed a no-op write and answered an F5 read using the
same auto-selected source `0x0041` for both requests. Use the actual source
and master addresses; substituting an address changes the CRC.

The code identifiers are hexadecimal; the values printed in Toshiba's DN
tables are decimal. For example, DN `20` is `0x20` (decimal 32), while
decimal 20 identifies DN `14` (`0x14`), the group address.

See the
[Toshiba service manual AE0-2101W, §9 DN table (printed pp. 161–164)](https://www.toshiba-aircon.co.uk/content/dam/public-toshiba/gb/documents/products/air-to-water-heat-pump/r32-estia-split-system/20230414_SM_AE0-2101W_R32_Hydro-_1XWH_M3_T6-9W_60-110-140_EN.pdf#page=162)
for the meanings and model-specific ranges. The table is separate from the
captured wire layout below.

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

`cur`, `max` and `min` are raw bytes. Interpret negative-capable codes as
signed two's-complement values, as in the DN A1 capture below. `F5` reads
the requested code.

Example, DN1A (heating flow upper limit), read from source `0x0041`:

```text
request:  A0:00:15:0B:00:00:41:08:00:00:14:F5:00:1A:00:1B:FA
reply:    18:0E:00:08:00:00:41:00:14:00:1A:2D:41:25:00:00:FE:32
```

`0x2D = 45 °C`, `0x41 = 65 °C` (max), `0x25 = 37 °C` (min).
DN `1A` is the Zone 1 heating-setpoint upper limit. The manual gives a
37 °C lower bound for this parameter and a model-dependent 55 or 65 °C
upper bound. DN `1B` is the separate Zone 1 heating-setpoint lower limit.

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
`00:15`. The ACK does not include the DN address or value. Only a separate
fresh readback of that code confirms the stored value.

Example, DN25 (cold-weather hot-water setpoint compensation, in K) 3 → 0:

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

## Interpreting the captures

- DN `09` is the boost target; DN `21` is the normal hot-water heat-pump
  stop threshold. Changing either proves that the stored value changed
  when read back, but does not measure operating behavior.
- An ACK and unchanged readback from a no-op establish communication;
  they do not prove that the controller stored a new value.
- The raw captures do not establish that other codes can be changed this
  way. Model identity, equipment configuration and protection settings
  such as DN `11`, `6B8`, `6BA`, `6BC`, `6BD` and `6D2` are commissioning
  parameters, not examples of writable control setpoints.
