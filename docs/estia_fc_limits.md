# Optional first-generation ESTIA Zone 1 FC limit checks

This change builds on the attributed SM/FC reader in PR319. It adds device-limit
validation for fixed Zone 1 targets, not a Zone 1 transaction reconciler.
It does not change ACK ownership, retry policy, mode/power command encoding,
the UART backend or other protocols. It is disabled by default.

```yaml
climate:
  - platform: toshiba_ab
    name: Toshiba Estia DHW
    frame_format: estia
    zone1_fc_limits: true
    zone1_fc_limits_status:
      name: Toshiba Zone 1 FC Limits
    zone1_climate:
      name: Toshiba Zone 1
      supports_cool: false
```

The status entity is optional; no new entities or reads are created by default.
Both options require the explicit `estia` format, and the status option requires
`zone1_fc_limits: true`. Visual climate ranges remain presentation settings.

## Source of limits

| Fixed target | Upper FC | Lower FC | Existing component envelope |
| --- | --- | --- | --- |
| Heating | 1A | 1B | 20–65 C |
| Cooling | 18 | 19 | 7–25 C |

Only a successful PR319 FC response, received after transmission and matched to
the active request's source/destination and returned code, updates the RAM cache.
Successful manual reads of these codes update the same owner. SM responses,
unsolicited FC traffic and the separate F5 DN reader do not populate it.
Values are interpreted as whole degrees C, as in the local R410A implementation.
Values above 127 are rejected as implausible for this nonnegative water-target
guard; this is a conservative implementation check, not a claim about a
manufacturer-specified register-wide range. Unsupported model encodings require
separate validation rather than silently accepting a fallback.

The accepted range is the intersection of the device pair and the existing
component envelope. For example, an FC1B=20 / FC1A=55 response allows 20–55 C;
the older generic upper bound of 65 C is not used as a fallback. A missing,
not-available, expired, reversed or empty-intersection pair rejects a new fixed
target. Nonfinite/outside targets also fail. Existing half-degree wire encoding
is retained; device FC bounds are integral degrees.

## Reading, refresh and lifecycle

Background reads use PR319's existing shared request context and normal
startup, discovery, read-only, DN, quarantine and dispatch gates. They do not
preempt a command or an active read. At least five seconds separate accepted
background attempts. Codes rotate so one failing code cannot starve the others;
each failed code has a 60-second retry backoff. Supported heating/cooling modes
of `zone1_climate` determine which pair is requested; with no climate frontend,
both pairs are read for direct setpoint users.

Successful values refresh after 24 hours and expire after 26 hours. A refresh
timeout does not immediately destroy a still-fresh value; it is visible in
diagnostics and is retried at the bounded rate. A `not_available` response
invalidates that code and suspends its automatic reads until a new bus session
or an explicitly successful manual read. Unavailable limits do not force a
power-state change. Expiry is latched during polling/validation so stale data
cannot become fresh after another full 32-bit uptime wrap.

Changing master/remote identity or protocol, losing the master, or enabling
read-only invalidates the cache. Nothing is persisted/restored. API reconnect
alone does not manufacture a new bus identity or reset learned bounds.

The cache does not immediately discover installer changes made from another
controller. Its maximum age is a bound on evidence freshness, not a physical
interlock or a guarantee of current installer configuration. An explicit manual
read can refresh it earlier. The heat pump remains responsible for its own
device-side interlocks.

## Command boundary

A combined fixed-mode+target request is checked before any mode or power
command is emitted. An invalid target therefore does not start Zone 1 and then
fail later. OFF requests remain dispatchable even with missing limits or an
invalid companion target; the target part is separately rejected. Auto retains
the existing behavior of ignoring fixed targets. Mode-only calls retain their
existing behavior and are not newly blocked by missing target limits.

Targets are checked at the enqueue boundary and again before physical dispatch,
including the existing ACK retry slot. A target that expires or becomes outside
updated bounds while queued is dropped, rather than sent using its old approval.
Known wrapped raw R410A Zone 1 target frames receive the same checks; arbitrary
opaque/malformed protocols are not assigned invented semantics. DHW-only
setpoints and Zone 1 OFF/mode packets are unaffected. No new actuator dispatcher
or retry owner is introduced. Priority/status-confirmed Zone 1 transitions remain
separate follow-up work.

## Diagnostics and verification

The optional diagnostic text includes heating/cooling pair state and values,
last FC code/result, last successful update (uptime milliseconds), last checked
target and rejection reason. Values shown with a non-ready state are not valid
limits. `target=nan` / `last_ok_ms=0` at startup are placeholders, not evidence of
a request/success. Changed snapshots are published; uptime is not incremented
in the state every second. Warnings explain target rejection even without the
status entity. Snapshot state is updated before synchronous publication callbacks,
and acceptance is rechecked afterward in case a callback invalidates the session
or enables read-only.

Native cache tests cover expiry, code rotation/backoff, missing/inverted/empty
pairs, invalid values, manual recovery, independent cooling limits and uptime
wrap. Real recording-UART host tests cover attributed reads, combined calls,
queue/retry/raw rejection, lifecycle and the existing startup/read-only rules.
Configuration and ESP8266 build fixtures enable the feature. Execution status
and any pending Linux host/hardware tests belong to the preparation report;
source code or compilation alone does not establish a deployed fix.

This candidate is not deployed. Returning to PR319's c899da9 commit removes the
feature without a persistent migration. Existing device firmware, HA state and
history are untouched by preparing the branch.
