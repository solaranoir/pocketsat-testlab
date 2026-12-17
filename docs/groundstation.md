# PocketSat Ground Station

Status: Phase 2 in progress. The framework is in place (#152): the package, the station
configuration, the event types and the per-tick API. Behaviour lands ticket by ticket;
the table at the end lists what each one adds. The design is
[ADR-0010](adr/0010-ground-station-architecture.md) (Accepted).

The ground station is shared infrastructure above the `TestTarget` boundary
(`docs/architecture.md` §3, §4.2). It runs the same against SIL and HIL targets, and
over the Phase 2 ideal link or the Phase 3 RF channel, because it never calls any of
them.

## The station is a pure component

`pocketsat.groundstation.GroundStation` takes simulated time, pass geometry and downlink
packets, and returns uplink packets and events. It never calls the target, the link or a
clock, and it draws no random numbers in Phase 2. The run loop
(`pocketsat.orchestrator.RunLoop`, #167, [below](#the-run-loop)) moves packets between
the station, the link (#153) and the target:

```mermaid
sequenceDiagram
    participant L as Run loop
    participant G as GroundStation
    participant K as Link
    participant T as TestTarget

    L->>G: 3. submit(command) for each due command
    L->>G: 3. begin_tick(now_us, geometry)
    G-->>L: Uplink(packets, events)
    L->>K: 4. carry_uplink(packets) → frames
    L->>T: 4. send(frame)
    L->>T: 5-6. apply_environment, advance(dt_us)
    L->>T: 7. receive() → frames
    L->>K: 8. carry_downlink(frames) → packets
    L->>G: 8-9. end_tick(now_us, packets)
    G-->>L: events
```

## API

| Call | When | Does |
|---|---|---|
| `GroundStation(config)` | once | Builds a station ready to run, in the state `reset` returns to |
| `reset(rngs)` | start of a run | Returns to the configured initial state at time 0. Phase 4's ground-station faults will request `groundstation.*` streams from `rngs` |
| `submit(command)` | step 3 | Queues a `Command`; returns the `CommandRef` that names it in every later event. Nothing is encoded yet |
| `begin_tick(now_us, geometry)` | steps 3-4, tick start | Pass state (#161), timeouts and retries (#155), then encoding queued commands while the radio may transmit (#154, #164). Returns `Uplink(packets, events)` |
| `end_tick(now_us, downlink)` | steps 8-9, tick end | Decodes each packet in arrival order (#156, #155, #158) and returns the events: per packet, frame-level events first, then the content |
| `telemetry` | any time | Read-only `TelemetryStore` of decoded telemetry (#157) |
| `link_statistics`, `pass_link_statistics` | any time | Downlink `LinkStatistics` since the last reset and for the current pass (#156) |
| `data` | any time | The `DataStore` of payload data received, reassembled by chunk ID, with its `DataStatistics` (#158). Read only |
| `outstanding_commands`, `unmatched_ack_count` | any time | Commands sent and not yet answered, and ACKs that answered none, since the last reset (#155) |

`now_us` is integer simulated microseconds (ADR-0003) and never goes back:
`begin_tick` gets the tick's start, `end_tick` its end (the time `SilTarget` gives the
flight computer), and the next `begin_tick` starts where the last tick ended. `geometry`
is a `PassGeometry` (`pocketsat.environment.geometry`) or `None` when no geometry model
runs; the station treats it as its pass prediction (ADR-0010 §6).

## The run loop

`pocketsat.orchestrator.RunLoop` (#167, ADR-0010 §7) runs the environment and geometry
models, the station, a link and any `TestTarget` together, one tick at a time, in the
step order of `docs/architecture.md` §8. It depends on `TestTarget` only, so the same
run drives `SilTarget`, `EchoTarget` or a HIL target.

```python
from pocketsat.groundstation import DEFAULT_STATION_CONFIG
from pocketsat.orchestrator import RunLoop, station_geometry

loop = RunLoop(SilTarget(), seed=42, geometry=station_geometry(DEFAULT_STATION_CONFIG))
loop.schedule(6_000_000, Command.set_mode(Mode.SCIENCE))
with loop:                                   # start(): connect, reset everything
    result = loop.run(until_us=3_600_000_000)
result.events, result.telemetry, result.data, result.issued
```

| Call | Does |
|---|---|
| `RunLoop(target, *, seed, tick_us=100 ms, station=None, link=None, environment=None, geometry=None, commands=())` | Builds the loop. Defaults: `GroundStation()`, `IdealLink()`, `NominalEnvironment()`, and no geometry (the link treats the spacecraft as always visible, the station is never in a pass). Checks the station's timeout against the tick (`StationConfig.check_tick`), and that an `OrbitGeometry` has the `NominalEnvironment`'s orbit period (ADR-0011 §4) and is seen from the station's location |
| `station_geometry(config, orbit=DEFAULT_ORBIT)` | An `OrbitGeometry` of `orbit` seen from the station `config` places (`station_location(config)`) |
| `schedule(at_us, command)` | Issues `command` to the station at step 3 of the first tick that starts at or after `at_us` (a time already past: the next tick). Same-tick commands go in time order, then scheduling order. Works before or during the run; `commands=` takes `ScheduledCommand`s |
| `start()`, `close()`; `with RunLoop(...) as loop` | `start` connects the target and resets target (`reset(seed)`), station and link (`reset(RngFactory(seed))`); `close` closes the target. Single use |
| `step()` | Runs one tick and returns a `TickResult`: tick number (`tick_id`), start and end time, the environment and geometry, the commands issued (`IssuedCommand`: what was scheduled and its `CommandRef`), the frames sent up, the raw frames received, and the station's events (`begin_tick`'s, then `end_tick`'s) |
| `run(until_us, *, stop_when=None)` | Steps until the clock reaches `until_us` (the first tick boundary at or after it), or until `stop_when(tick_result)` is true; returns a `RunResult` |
| `result()` | The `RunResult` so far: master seed, tick length, tick count, end time, every event, every issued command, and the station's `telemetry` and `data` stores |
| `events`, `issued`, `pending`, `station`, `link`, `rngs`, `master_seed`, `now_us`, `tick_count` | Read-only views of the run |

Steps 1 (faults) and 10 (assertions) are no-ops until Phases 4 and 5; a test can still
inject a target fault between two `step()` calls, as story #145's test does. The CLI
(#166) and the milestone scenario (#168) build on this loop.

The Phase 1 nominal harness (`tests/sil/_nominal_scenario.py`, #63) stays on its own
loop: its golden capture numbers the uplink from 1, the station from 0, so on the run
loop the capture's four ACK frames would change. `tests/sil/test_run_loop_sil.py` checks
that this is the only difference (slow).

**Cost.** The loop adds the pass geometry, the station's two calls and their decoding,
and the link to the spacecraft stack's time per tick: about 13 µs on a laptop, about 30%
of the stack. `tests/sil/test_performance_budget.py` holds the whole loop to the
orbit-average budget (about 95 µs against 100 on the slower CI ubuntu runners); the
figures are in [spacecraft.md](spacecraft.md#performance-budget-78).

## Configuration

`StationConfig` is a frozen, validated record, injected at construction like the
spacecraft settings (ADR-0005). Change single values with `dataclasses.replace()`.

| Field | Default | Why |
|---|---|---|
| `callsign` | `N0CALL` | The placeholder callsign amateur software uses, so no real station is named. Never on the wire (ADR-0010 §9) |
| `latitude_deg`, `longitude_deg` | 40.0, -105.0 | A mid-latitude station that sees several passes a day |
| `altitude_km` | 1.6 | Matches that location; validated in -0.5 to 9.0 km |
| `elevation_mask_deg` | 10.0 | Below about 10° passes are long-range and often blocked by terrain. The station's operating limit (AOS/LOS, transmit permission); the link applies the geometric horizon separately (ADR-0010 §5) |
| `uplink_frequency_hz` | 145 850 000 | 2 m amateur-satellite sub-band |
| `downlink_frequency_hz` | 435 500 000 | 70 cm amateur-satellite sub-band |
| `command_timeout_us` | 2 000 000 | 20 ticks at 100 ms. Command to ACK is the same tick at the default tick, a few ticks late for a RESET at short ticks (ADR-0008 §6a) |
| `command_retry_count` | 2 | Retries after the first attempt, 0 to 10. RESET is never retried (below) |
| `identification_interval_us` | 600 000 000 | 10 minutes, the interval amateur rules commonly require |
| `max_uplink_command_count` | 4 | Most COMMAND frames per tick (#154). Each command's 14-byte ACK comes down in the same tick, and the default downlink carries 120 bytes per 100 ms tick, so four ACKs (56 bytes) still leave room for a 36-byte TELEMETRY frame |
| `command_expiry_us` | `None` | How long after its due time an unsent command is dropped as `CommandFailed` (`EXPIRED`) (#154). `None` keeps it queued for the next pass |
| `data_chunk_size_bytes` | 64 | Payload chunk size (#158). Not on the wire: both ends are configured with it (ADR-0009 §6), so it must equal the spacecraft's `PayloadConfig.chunk_size_bytes`, whose default it matches |
| `doppler_correction` | `True` | Tune the radio for the predicted Doppler shift each tick of a pass (#162, [Doppler and radio tuning](#doppler-and-radio-tuning)). `False` leaves the radio on the nominal frequencies: the switch Phase 4's Doppler tracking error uses (`docs/architecture.md` §9) |
| `tuning_step_hz` | 10 | The radio's tuning resolution (#162): corrections are whole steps, so the residual is at most half a step. 10 Hz is a common CAT frequency resolution of amateur transceivers |

`StationConfig.check_tick(tick_us)` rejects a timeout shorter than the longest
legitimate answer (`max_answer_latency_us`, see [Command outcomes](#command-outcomes)),
so a command answered as late as the protocol allows never times out.

## Commands, references and retries

Each submitted command gets a `CommandRef`, numbered from 0 after each reset and never
sent. Each attempt is a new COMMAND frame with its own uplink sequence number (the
station's uplink counter starts at 0 on reset and wraps `0xFFFF` → `0x0000`), linked to
the command by its `CommandRef` (ADR-0010 §2).

Retries follow a policy per command (#155). `PING`, `SET_MODE`, `ENTER_SAFE_MODE` and
`BEGIN_DOWNLINK` are safe to repeat (ADR-0009 §4). `RESET` is not: the spacecraft
accepts it in every mode, BOOT included, so a retry after a lost ACK reboots it a second
time. A RESET that times out is reported as `CommandFailed` (`NOT_RETRYABLE`) and the
scenario decides.

## Uplink

`submit(command, *, due_us=None)` queues a command; `begin_tick` sends it
(`pocketsat.groundstation.uplink`, #154). In `begin_tick`, after pass state and timeouts:

1. **Expiry.** With `command_expiry_us` set, every queued command still waiting
   `command_expiry_us` after its due time is dropped and reported as `CommandFailed`
   with reason `EXPIRED`. This is checked whether or not the gate is open, so a command
   queued through a whole outage still expires on time.
2. **Gate.** If the transmit gate is closed, nothing is sent and the commands stay
   queued. The gate is a function of simulated time, `transmit_gate(now_us) -> bool`,
   given to the constructor (`GroundStation(config, transmit_gate=...)`). It defaults to
   `always_open` until radio control (#164) supplies the real one, and it must be
   deterministic.
3. **Send.** Due commands (`due_us <= now_us`) are encoded into COMMAND frames
   (`encode_command`, ADR-0009 §3) in order of due time, then submission order, at most
   `max_uplink_command_count` per tick. A command that is not yet due never holds back
   one that is. Each frame takes the next uplink sequence number and gets a
   `CommandSent` event (`retry_count` 0).

`due_us` defaults to the station's current time, the time of its latest `begin_tick` or
`end_tick`, so a command submitted at step 3 goes out in the same tick's `begin_tick`. A
due time in the past is due at once. The uplink sequence starts at 0 on `reset` and
wraps `0xFFFF` → `0x0000`. `Uplink.events` lists expiries first, then one
`CommandSent` per packet in transmission order. Uplink packets carry only the frame;
the link fills any link attributes.

Retries are queued by ACK correlation (below) with the attempt's `retry_count`, and
then go through the same expiry, gate and per-tick limit.

## Command outcomes

`pocketsat.groundstation.commands` (#155) closes the loop on every command sent. Every
command ends in exactly one of `CommandAcked`, `CommandNacked` or `CommandFailed`;
`outstanding_commands` lists those still waiting.

- **Correlation.** Each decoded ACK/NACK (`decode_ack`, #156) answers the attempt whose
  uplink sequence it names, if it also echoes that attempt's command ID (ADR-0009 §4).
  The first answer resolves the command: `CommandAcked`, or `CommandNacked` with the
  reason as a `DecodeReason` or `RejectReason` member (reported by name). The event
  follows the ACK frame's frame-level events in `end_tick`.
- **Late answers.** A command's earlier attempts stay matchable until it is resolved: an
  ACK for an attempt that timed out still answers the command, since the spacecraft did
  execute it. If the retry is still queued (gate closed), it is cancelled.
- **Unmatched answers.** An ACK for an unknown sequence, with a mismatched command ID,
  or for a command already resolved (a duplicate, or an answer after the command
  failed) is an `UnmatchedAck` event and counted in `unmatched_ack_count`. Never an
  error.
- **Timeouts.** An attempt sent in `begin_tick` at `t` times out in the first
  `begin_tick` at or after `t + command_timeout_us` with no answer decoded.
  `end_tick` runs before the next `begin_tick`, so an answer decoded at exactly the
  timeout is not a timeout. Only a command's latest attempt can time out.
- **Retries** (ADR-0010 §2). A timed-out command gets `CommandTimedOut` with
  `will_retry`. A retry is queued due at the timeout, so with the gate open it goes out
  in the same `begin_tick`, as a new COMMAND frame with a new uplink sequence and the
  next `retry_count`. After `command_retry_count` retries the command fails with
  `RETRIES_EXHAUSTED`. `RESET` is never retried (`NON_RETRYABLE_COMMANDS`): it fails
  with `NOT_RETRYABLE` after its first timeout. A retry that expires in the queue fails
  with `EXPIRED` (#154) and its command is forgotten.
- **Order.** `begin_tick` returns timeouts (and failures) first, in command reference
  order, then the uplink queue's expiries and `CommandSent` events.

**The timeout bound.** `max_answer_latency_us(tick_us, downlink_rate_bytes_per_s=1200)`
is the longest a legitimate answer takes from `begin_tick` to `end_tick`, and
`StationConfig.check_tick` requires `command_timeout_us` to be at least that:

- A command sent at `t` reaches the flight computer in the tick starting at `t`. In a
  whole-frame tick its answer comes down in the same tick and is decoded at `t + tick`
  (ADR-0004, "command → ACK, same tick").
- In streaming ticks the answer can wait behind the rest of a frame in transmission (at
  most 77 bytes), up to 8 held ACK/NACK frames, and its own 14 bytes: 203 bytes
  (ADR-0008 §5), plus one byte for the fraction of a byte the tick capacity carries.
  That airtime, rounded up to whole ticks and never less than one tick, is the bound.
- A RESET's deferred reboot (ADR-0008 §6a) waits for its ACK, so it adds nothing.

| Tick | Bound at 1200 bytes/s |
|---|---|
| 100 ms (default) | 200 ms (2 ticks; the worst case needs 170 ms of airtime) |
| 30 ms | 180 ms (6 ticks) |
| 2 s | 2 s (1 tick) |

The default timeout, 2 s, satisfies every tick up to 2 s. An ACK suppressed because a
ninth is due while eight are held, or lost while the transmitter is off, is a timeout:
the protocol never delivers it.

## Events

Every event is a frozen record whose first field is `time_us`. `StationEvent` is their
union and `EVENT_TYPES` lists them. The station keeps no event history; the run loop
collects the events. The console (#165) and assertions read only events and the
telemetry store, so a new observable is a new event type.

| Event | Emitted by | Fields besides `time_us` |
|---|---|---|
| `Aos` | pass state (#161) | `pass_id`, `azimuth_deg`, `elevation_deg` |
| `Los` | pass state (#161) | `pass_id`, `azimuth_deg`, `elevation_deg`, `max_elevation_deg` |
| `CommandSent` | uplink (#154) | `command_ref`, `command_id`, `sequence`, `retry_count` (0 on the first attempt) |
| `CommandAcked` | ACK correlation (#155) | `command_ref`, `sequence` |
| `CommandNacked` | ACK correlation (#155) | `command_ref`, `sequence`, `reason` (`DecodeReason` or `RejectReason`) |
| `CommandTimedOut` | ACK correlation (#155) | `command_ref`, `retry_count`, `will_retry` |
| `CommandFailed` | ACK correlation (#155), uplink expiry (#154) | `command_ref`, `reason` (`FailureReason`: `RETRIES_EXHAUSTED`, `NOT_RETRYABLE`, `EXPIRED`) |
| `UnmatchedAck` | ACK correlation (#155) | `sequence`, `command_id` |
| `TelemetryReceived` | decoding (#156) | `sequence`, `telemetry` |
| `DataChunkReceived` | DATA (#158) | `sequence`, `chunk_id`, `content_ok`, `duplicate` |
| `FrameRejected` | decoding (#156) | `reason` (`RejectionReason`: sync, length, CRC, type, payload, wrong direction), `frame` |
| `SequenceGap` | decoding (#156) | `sequence` (received), `missing_count`; the expected sequence is `(sequence - missing_count) mod 65536` |
| `SpacecraftRebooted` | decoding (#156) | `sequence`, `boot_count` |
| `RadioStateChanged` | radio control (#164) | `state` (`RadioState`) |
| `StationIdentified` | radio control (#164) | `callsign` |
| `RadioTuned` | Doppler tuning (#162) | `uplink_doppler_hz`, `downlink_doppler_hz` (predicted shifts), `uplink_frequency_hz`, `downlink_frequency_hz` (tuned transmit and receive, whole Hz), `uplink_residual_hz`, `downlink_residual_hz` |

A COMMAND frame received on the downlink, as `EchoTarget` produces, is a
`FrameRejected` with reason `WRONG_DIRECTION` and its bytes. Frames the link drops are
counted by the link, not the station, which never sees them.

## Downlink

`end_tick` hands each packet, in arrival order, to the `DownlinkDecoder`
(`pocketsat.groundstation.downlink`, #156). Nothing raises for any received bytes.

1. **Frame decoding.** A frame that fails `decode_frame` is `FrameRejected` with reason
   `SYNC`, `LENGTH`, `CRC` or `TYPE`. A valid COMMAND frame is `WRONG_DIRECTION`. Neither
   takes part in sequence tracking: a failed frame's header cannot be trusted, and a
   COMMAND frame is not downlink.
2. **Sequence tracking.** Every valid downlink frame, of any type, is checked against
   the one downlink counter (ADR-0009 §7). With `s` received, `e` expected and
   `d = (s - e) mod 65536`:

   | Case | Read as | Missing |
   |---|---|---|
   | First frame after a station reset | in order | 0 |
   | `d == 0` (includes `0xFFFF` → `0`) | in order | 0 |
   | `s == 0`, `d != 0` | restart (reboot) | 0: the old count's lost frames are unknowable |
   | `0 < d < 32768` | gap (wrap included) | `d` |
   | `d >= 32768` | restart whose first frames were lost | `s` (frames `0 .. s - 1`) |

   A gap emits `SequenceGap` before the frame's content. A wrap that lost exactly the
   frames up to `0xFFFF` is indistinguishable from a reboot and is read as a restart.
3. **Content**, by frame type. TELEMETRY decodes into `TelemetryReceived`, followed by
   `SpacecraftRebooted` when its `boot_count` is higher than the previous telemetry's.
   The reboot is confirmed by the boot count, not the header, so it is reported even if
   the restart itself was hidden by a gap. Each ACK/NACK is correlated with its
   command, and its outcome event follows (#155, "Command outcomes"). DATA decodes into
   a chunk that the `DataStore` checks, stores and answers with `DataChunkReceived`
   (#158, below). Decoded telemetry is also stored in the telemetry store (#157, below).
   A payload that does not decode for its type is `FrameRejected` with reason
   `PAYLOAD`; its sequence was already tracked, because the CRC vouched for the header.

**Link statistics** (`LinkStatistics`): packets received, rejected (in total and per
reason), frames missing, and sequence restarts. `GroundStation.link_statistics` counts
since the last reset and `pass_link_statistics` since the current pass began: the pass
state machine (#161, "Pass state" below) calls `DownlinkDecoder.start_pass()` at each
AOS. A station never given geometry stays in one pass for the whole run.

## Telemetry store

`GroundStation.telemetry` is a `TelemetryStore` (`pocketsat.groundstation.telemetry`,
#157). The downlink decoder appends one `TelemetryRecord` per decoded TELEMETRY frame;
everyone else only reads it, and `reset` empties it.

- **Record:** the decoded `Telemetry`, `time_us` (receive time: the end of the tick,
  integer µs), `sequence` (the frame's downlink sequence) and `pass_id` (0 before the
  first AOS, then the pass number: the pass state machine, #161, calls
  `DownlinkDecoder.start_pass()` at each AOS).
- **Queries:** `latest`, `latest_value(name)`, `window(start_us, end_us)` (half-open,
  receive time), `pass_ids` and `by_pass(pass_id)`, `history`, iteration and `len`.
- **Engineering units:** `Telemetry` already holds each value in its unit at wire
  resolution. `TELEMETRY_QUANTITIES` is the one table of units and resolutions, one row
  per wire field in payload order, and a test checks it against `docs/protocol.md`
  ("Layout and mapping"): `bus_v` in V (0.001), `soc` as a fraction (0.001),
  temperatures in °C (0.01), `pointing_error_deg` in ° (0.01), counters as is.
  `record.value(name)` returns a value, `record.state_name(name)` the name of a mode or
  state (for example `"NOMINAL"`), and `record.flag_names` the flags set, in bit order.
- **Retention:** at most `StationConfig.telemetry_retention_count` records (default
  20 000: about 5.5 hours of continuous reception at the default 1 s telemetry cadence,
  or several days of passes, in about 10 MB). When full, the oldest record is dropped and counted in
  `dropped_count`; queries see only retained records.

## Pass state

`begin_tick` first updates the pass state from `geometry` against
`StationConfig.elevation_mask_deg` (`pocketsat.groundstation.passes`, #161), so this
tick's AOS or LOS comes before the tick's uplink events.

- **AOS** is the first tick whose geometry is at or above the mask: `Aos` with the pass
  number (from 1 after each reset), azimuth and elevation. The decoder's per-pass link
  statistics restart (`DownlinkDecoder.start_pass()`), so `pass_link_statistics` counts
  from AOS to the next AOS.
- **LOS** is the first tick below the mask: `Los` with the pass number, azimuth,
  elevation, and the pass's maximum elevation (the highest sample of the pass).
- **`pass_state`** (`PassState`): `in_pass`, `pass_id` (the current pass, or the last
  one; 0 before the first AOS) and the maximum elevation so far in the current pass.
- **Sampling.** The geometry is sampled at each tick's start, so AOS and LOS are within
  one tick of the true crossing, and the maximum elevation is at most the true peak and
  within the elevation change of half a tick of it (2.2e-5° measured over a day at
  100 ms; 0.031° at a 10 s tick).
- **No hysteresis and no minimum pass duration.** Neither ADR-0010 nor ADR-0011 calls
  for one: the geometry is deterministic and noise-free, so it crosses the mask once
  each way, and a pass that grazes the mask for one tick is a real pass. If Phase 4's
  tracking-error faults make the station's elevation chatter around the mask,
  hysteresis belongs with them.
- **No geometry** (`None`) leaves the state unchanged and emits nothing: a station
  never given geometry is never in a pass, and the whole run is one pass for the link
  statistics.
- **The mask is policy, not physics** (ADR-0010 §5). The link delivers frames above the
  geometric horizon (0°), so between the horizon and the mask frames still arrive while
  the station is not in a pass; radio control (#164) stops transmission below the mask.

Story #147's test (`tests/sil/test_pass_state_story.py`) checks one day of the default
orbit and station (#160): AOS and LOS within one tick of the predicted crossings
(`OrbitGeometry.next_pass`), maximum elevations matching, and, with the mask at 0° so
that passes and link visibility coincide, frames delivered only during passes. The fast
suite runs the day at a 10 s tick; a slow test repeats the AOS/LOS check at 100 ms.

## Doppler and radio tuning

Doppler shift (#162) is `Δf = -f · ṙ / c` (ADR-0011 §6): first order, arithmetic only,
with `c` = 299 792.458 km/s. It is positive while the spacecraft approaches (range rate
`ṙ < 0`), zero at closest approach and negative while it recedes; in LEO it reaches about
±10 kHz on the 435.5 MHz downlink and ±3.4 kHz on the 145.85 MHz uplink.
`pocketsat.doppler.doppler_shift_hz(frequency_hz, range_rate_km_per_s)` computes it. It
sits beside `pocketsat.link` because both sides use it and it depends on neither (the
`pocketsat.rf` package is Phase 3's).

- **On packets.** `IdealLink` puts the true downlink shift on every downlink packet it
  delivers with geometry, `Packet.doppler_hz`: the shift of
  `IdealLink(downlink_frequency_hz=...)`, which the run loop sets to the station's
  `downlink_frequency_hz` (default 435 500 000, the station default). Uplink packets
  leave the link as frame bytes, so the uplink shift is reported in `RadioTuned`.
- **Tuning.** In `begin_tick`, on every tick of a pass (from the AOS tick, after the
  `Aos`; not on the LOS tick), the station predicts both shifts from its geometry (its
  pass prediction, ADR-0010 §6) and retunes (`pocketsat.groundstation.tuning`): it
  receives on `downlink_frequency_hz + correction` and transmits on
  `uplink_frequency_hz - correction`, so the spacecraft hears the nominal uplink. Each
  correction is the shift rounded to whole `tuning_step_hz` (ties up). A `RadioTuned`
  event reports the shifts, the tuned frequencies and the **residuals** (shift minus
  correction): for the uplink, the offset from nominal at which the spacecraft hears the
  station; for the downlink, the received carrier's offset from the tuned frequency.
- **Tolerance.** With `doppler_correction` on, both residuals are at most
  `tuning_step_hz / 2` (5 Hz by default), against a shift of up to about 10 kHz. In
  Phase 2 the station's geometry is the link's, so this holds against the packets'
  `doppler_hz` too.
- **Correction off.** With `doppler_correction=False` the radio stays on the nominal
  frequencies and each residual is the full shift. Phase 4's Doppler tracking error uses
  this switch, or gives the station a perturbed geometry; the true residual is then the
  packets' `doppler_hz` against the tuned receive frequency.
- **Not tuned outside a pass.** Between the geometric horizon and the elevation mask the
  link still delivers frames, with their `doppler_hz`, but the station is not operating
  and emits no `RadioTuned`. A run at the default 100 ms tick emits one `RadioTuned` per
  tick of each pass (about 6 000 for a 10-minute pass).

`tests/sil/test_doppler_story.py` runs a 60° pass of the default orbit at 100 ms: the
shift falls from positive to negative through the pass and changes sign within a tick of
closest approach, the residuals stay within half a step (and the packets' shift within
half a step of the tuned receive frequency), and with correction off the residual is the
full shift.

## DATA

DATA chunks go to the station's `DataStore` (`pocketsat.groundstation.data`, #158),
`GroundStation.data`. Every DATA frame gives one `DataChunkReceived`.

- **Content check.** A chunk's content is `chunk_content(chunk_id, chunk_size)` (#43),
  at the station's `data_chunk_size_bytes`. A chunk that does not match, including one
  of another length, is **corrupted** (`content_ok` false): counted and never stored, so
  a later good copy of that ID is still stored.
- **Stored once.** A good chunk is stored by ID. A chunk whose ID is already stored is a
  **duplicate** (`duplicate` true): counted, and the stored copy kept. A corrupted copy
  of a stored ID is counted as corrupted and also flagged `duplicate`.
- **Order.** Chunks are stored by ID whatever order they arrive in; `chunk_ids()` lists
  them in ID order and `chunk(chunk_id)` returns one.
- **Missing IDs.** Within a downlink session chunk IDs go up by one and are released once
  sent (ADR-0009 §6), so an ID never stored between the lowest and highest stored is
  lost. Missing IDs are reported as `ChunkRange`s (`first_id`..`last_id`), so a loss of
  any size is one entry: for the run, and for the current pass between the lowest and
  highest ID stored in that pass.

**DATA statistics** (`DataStatistics`, `data.statistics` since the last reset and
`data.pass_statistics` for the current pass): chunks received, stored, duplicate and
corrupted; content bytes received and stored; the missing ranges and their count; the
times of the first and last chunk; and the rate, `data_rate_bytes_per_s`: the content
bytes received after the first chunk divided by the time from the first chunk to the
last (`None` until two chunks arrived at different times). The DATA pass begins with the
link statistics' pass (`DownlinkDecoder.start_pass()`, #161); stored chunks are kept
across passes.

Story #146's test (`tests/sil/test_station_story_146.py`) runs ten minutes of SCIENCE
and a DOWNLINK pass against `SilTarget` through the ideal link, with the station sending
the commands, and checks every telemetry frame decoded, every chunk stored once, in
order, verified and none missing, and no frame errors or gaps.

## Mission console

`pocketsat.groundstation.console` (#165) turns events into a text log for people and a
JSON-lines log for reporting (Phase 6) and assertions. It is the station's presentation
layer (ADR-0010 §4, `docs/architecture.md` §4.2): it reads nothing but events, writes
to injected text streams, and never imports a target, the link or a clock.

```python
console = MissionConsole(text=sys.stdout, log=log_file)   # either stream may be None
console.emit_all(uplink.events)                           # after begin_tick
console.emit_all(station.end_tick(now_us, downlink))      # after end_tick
```

| Name | Does |
|---|---|
| `MissionConsole(text, log)` | `emit(event)` writes one text line and one JSON line (each ending in `\n`) and returns the text line; `emit_all(events)`; `reset()` forgets earlier events (after a station reset) |
| `format_event(event, state)` | One text line, without the newline |
| `event_record(event)`, `event_json(event)` | The structured record as a dict, and as one compact JSON line |
| `format_time(time_us)` | `T+HH:MM:SS.t` |
| `ConsoleState` | What the console remembers: the command ID of each command not yet resolved, and the count of DATA chunks stored |

### Text lines

```
T+HH:MM:SS.t  TAG    detail
```

The time is the event's `time_us`, truncated to the tenth of a second with integer
arithmetic; hours grow past 99. The tag is padded to six characters. Angles are
written to 0.1°, telemetry values to their wire resolution (`TELEMETRY_QUANTITIES`:
volts to 0.001, SOC to 0.001, °C and pointing error to 0.01), modes, states and
reasons by enum name, and flags by name in bit order (`none` when clear). Units are
ASCII (`deg`, `V`, `C`, `B`).

| Event | Tag | Detail |
|---|---|---|
| `Aos` | `AOS` | `pass 1 az 213.4 deg el 10.0 deg` |
| `Los` | `LOS` | `pass 1 az 45.2 deg el 10.0 deg max el 62.3 deg` |
| `CommandSent` | `CMD` | `#3 PING sent seq 12`; a retry adds `retry 2`; an unassigned ID is hex (`0x7F`) |
| `CommandAcked` | `CMD` | `#3 PING ACK seq 12` |
| `CommandNacked` | `CMD` | `#3 SET_MODE NACK BOOT_IN_PROGRESS seq 12` |
| `CommandTimedOut` | `CMD` | `#3 PING timed out attempt 1, retrying` or `..., no retry` |
| `CommandFailed` | `CMD` | `#3 RESET FAILED NOT_RETRYABLE` |
| `UnmatchedAck` | `CMD` | `unmatched ACK RESET seq 9` |
| `TelemetryReceived` | `TLM` | `seq 77 SCIENCE boot 2 soc 0.500 bus 7.200 V batt -3.50 C elec 21.07 C radio RX_TX att STABILIZED point 1.25 deg payload ACQUIRING buf 4096 B flags low_battery,over_temp` |
| `DataChunkReceived` | `DATA` | `chunk 12 seq 345 stored, 13 chunks stored`; or `duplicate`, `CORRUPT`, `CORRUPT duplicate` |
| `FrameRejected` | `FRAME` | `rejected CRC 22 bytes` |
| `SequenceGap` | `GAP` | `seq 2 missing 3 (expected 65535)` |
| `SpacecraftRebooted` | `REBOOT` | `boot 3 seq 0` |
| `RadioStateChanged` | `RADIO` | `TRANSMIT` |
| `StationIdentified` | `ID` | `W1AW/3` |
| any other event type | `EVENT` | `TypeName field=value ...`: every field but `time_us`, in declaration order |

Command lines name the command once its `CommandSent` has been seen (the ACK, NACK,
timeout and failure events carry only the `CommandRef`); the name is forgotten when the
command is resolved, so the state stays bounded. The DATA tally counts chunks stored
(good and not a duplicate) since the console was built or reset. Both come from earlier
events, so the text is a function of the event sequence alone.

The generic line writes booleans as `true`/`false`, `None` as `none`, enums by name,
flags joined by `|`, a `CommandRef` as `#n`, bytes as hex, floats as Python's
shortest round-trip `repr`, and a string as is, or JSON-quoted if it is empty or
contains whitespace. A value with no deterministic form (a set, for example)
raises `TypeError` rather than print something that could vary.

**Adding an event type** (#162, #163, #164 and later): until it has a formatter, its
events print the generic line and a full JSON record, so nothing is lost. To give it a
line, add one function `(event, state) -> (tag, detail)` decorated with
`@_formats(NewEvent)` in `console.py` and an expected line in
`tests/unit/test_mission_console.py`, whose test checks that every member of
`EVENT_TYPES` has both. Doppler and SNR indicators arrive with #162 and #163; `Packet`
link attributes are not on any event yet, so the console shows none. #164 emits
`RadioStateChanged` and `StationIdentified`, which already have lines.

### JSON lines

One compact object per event, in the same order as the text lines:

```json
{"event":"CommandNacked","time_us":754512345,"command_ref":3,"sequence":12,"reason":"BOOT_IN_PROGRESS"}
```

- `event`: the event's type name. Then every field of the event in declaration order,
  starting with `time_us` (integer µs).
- Enums by name (`"SCIENCE"`, `"RX_TX"`, `"CRC"`); flags as a list of names in bit
  order (`[]` when clear); a field declared `int` is always a number, even when it
  holds an `IntEnum` member (`command_id`); `command_ref` as its number; bytes
  (`FrameRejected.frame`) as lowercase hex; floats as Python's shortest round-trip
  `repr`, so they read back exactly; `TelemetryReceived.telemetry` as a nested object
  with every `Telemetry` field in payload order and engineering units.
- No spaces, ASCII only (`ensure_ascii`), and non-finite floats are refused, so every
  line is strict JSON.

### Determinism

The output is a pure function of the events: no clock, no random numbers, fixed key
order and float formatting that does not depend on the platform (CPython formats floats
itself, correctly rounded). Two runs with the same seed give byte-identical text and
JSON lines; `tests/sil/test_console_sil.py` checks that over a short pass against
`SilTarget` (AOS, command ACKs and NACKs, telemetry, DATA, a RESET and the reboot, LOS).
Streams opened by a caller should use UTF-8 and `newline="\n"` so the bytes are the same
on every operating system. The `pocketsat` command that prints the console (#166) and its
byte-for-byte story test (#149) build on this.

## Determinism

The package is scanned by the determinism guard (`tests/unit/test_determinism_guard.py`,
`GROUNDSTATION_MODULES`): no wall-clock time, no global random, portable arithmetic only
(ADR-0003, ADR-0006).

## What each ticket adds

| Ticket | Adds |
|---|---|
| #152 | This framework: package, `StationConfig`, events, per-tick API (stubs below) |
| #153 | `Link` and `IdealLink` (`pocketsat.link`) |
| #154 | Command queue, uplink sequencing and encoding in `begin_tick` |
| #155 | ACK/NACK correlation, timeouts and the retry policy |
| #156 | Downlink frame decoding, sequence gaps, reboot detection in `end_tick` |
| #157 | The telemetry store and its history |
| #158 | DATA reception and chunk reassembly |
| #161 | AOS/LOS pass state from `geometry` |
| #162, #163 | Doppler tuning and the SNR indicator |
| #164 | Radio control: transmit permission and station identification |
| #165, #166 | Mission console and the `pocketsat` CLI command |
| #167 | The run loop, `pocketsat.orchestrator.RunLoop` |
