# First-generation ESTIA service reads

With `frame_format: estia`, `toshiba_ab.query_sensor` reads one Service Monitor
(SM) item and `toshiba_ab.query_fc` reads one Function Code (FC) item. These
actions send read requests, not heating or configuration writes. They are not
R32/A0 actions. No extra reads are scheduled unless an action is invoked.

```yaml
climate:
  - platform: toshiba_ab
    id: toshiba_estia
    name: Toshiba Estia
    frame_format: estia
    manual_sensor_query:
      value:
        name: Manual Read Value
      type:
        name: Manual Read Type
      code:
        name: Requested Code
      returned_code:
        name: Returned Code
      status:
        name: Read Status
      raw:
        name: Raw Read Value

script:
  - id: read_outdoor
    then:
      - toshiba_ab.query_sensor:
          id: toshiba_estia
          address: 0x61
  - id: read_heating_limit
    then:
      - toshiba_ab.query_fc:
          id: toshiba_estia
          address: 0x1A
```

All result entities are optional. `address` is a byte (0–255), including a
templated byte; FC zero is rejected because this action uses the captured F1
navigation convention: request `FC - 1`, then require the selected FC in the
reply. The existing direct F5 DN reader for `curve_shift` is retained. The two
read paths exclude each other because their replies use the same opcode.

`code` is the requested hexadecimal item. `returned_code` is set only for a
successful FC read; short SM replies contain no item identifier. `raw` is the
received word in hexadecimal. The manual numeric value is an unscaled signed
16-bit SM value, or an unsigned FC byte. For example, `0xFFFC` is SM −4.
Configured `sensors:` still apply their own scale and receive the same successful
SM response. A mixed-purpose manual value intentionally has no fixed unit or
state class. For permanent temperature history, use a configured sensor.

The result starts as unknown. Each accepted manual call clears its old value,
raw word and returned code, then reports `queued` and `waiting_response`.
`ok` means a matching reply was received. Failure statuses include
`not_available`, `queue_timeout`, `timeout`, `mismatch`, `session_changed`,
`disconnected`, `blocked_read_only`, `blocked_startup`, `master_unconfirmed`,
`address_unavailable`, `unsupported_frame_format`, `invalid_code`, `busy` and
`quarantine`. Failures are also logged. A second call while a manual read is
active is rejected without replacing the first call's diagnostic result.

Scheduled SM polling and manual reads share one R410A request context. Replies
must be checksum-valid, addressed directly from the expected master to this
controller, and received after the request was actually sent. Broadcast and
unsolicited replies are ignored. FC replies must also repeat the expected code.
Read-only, startup silence, address availability, master keep-alive timing and
the existing common UART dispatcher remain in force.

Queue wait is bounded to 30 seconds; response wait starts at actual transmission
and uses the existing 2.5-second sensor timeout. A completed, failed or cancelled
transmitted SM read adds one timeout interval of drain time. This also applies
after success so duplicate ID-less replies cannot become the next sample. This
bounded drain is a mitigation: the wire format cannot distinguish an arbitrarily
late reply from a new reply with the same addresses. No reply-ID guarantee is
claimed. Controller/master/protocol changes and read-only cancel pending reads
and remove their queued frames. Requests and results are RAM state; they are
not restored or replayed after reboot. An API reconnect does not itself send a
new read or restart an active bus transaction.

Raw SM/FC/DN reads from this controller identity must use the managed read APIs;
the generic raw-frame/action and `send_command` routes reject those service
requests so their unidentified replies cannot contaminate managed reads.
Other raw traffic and other protocols retain their existing behavior.

### F1 menu navigation

F1 returns the item after the supplied cursor. On an HWS-P1105XWHT9-E with
HWS-AMS54, the wall controller used these cursor -> target pairs (hex):
`0F -> 15`, `27 -> 29`, `29 -> 2B`, `40 -> 42`, `4E -> 50`, `50 -> 52`.
Other codes retain the target minus one convention. Menu layouts may vary.
Only the outgoing cursor changes. A reply for FC01 after a menu wrap cannot
satisfy FC29 or FC2B. Direct F5 DN reads use a separate path.

With frequent scheduled sensor reads, the queue and SM drain interval can
leave few openings for manual requests. On `busy` or `quarantine`, wait for
an idle interval before retrying. Space out scheduled polling if necessary.
