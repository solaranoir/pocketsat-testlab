# PocketSat Test Lab — Architecture

Status: Phase 1 complete (#65), Phase 2 in progress; reflects ADR-0002 (TestTarget), ADR-0003 (time and determinism), ADR-0004 to ADR-0008 (the Phase 1 spacecraft model), ADR-0009 (the Phase 1 wire payloads), and ADR-0010 (the ground station). Decisions marked **(ADR-000N)** are recorded in the named ADR.

## 1. Purpose

PocketSat Test Lab is a SIL/HIL test platform. It executes repeatable mission scenarios against a spacecraft-under-test, over a simulated RF link, through a simulated amateur-radio-style ground station. The spacecraft-under-test is either a Python simulation (SIL) or a microcontroller running flight software (HIL).

The product is the **test infrastructure**: scenario definition, orchestration, fault injection, reproducibility, and reporting.

## 2. Design principles

1. **One scenario, many targets.** Scenarios never know whether the target is SIL or HIL.
2. **Determinism first.** Given the same scenario and seed, a SIL run is bit-for-bit reproducible.
3. **Faults are test inputs.** Packet loss, Doppler error, resets, and outages are reusable, declarative objects.
4. **Messages, not shared state.** Components exchange typed messages across explicit boundaries.
5. **Progressive realism.** Pure simulation first, MCU-backed HIL next, real RF later (v2).

## 3. System overview

```mermaid
flowchart TB
    SC[Scenario YAML] --> ORCH[Test Orchestrator<br/>owns SimClock and RngFactory]
    ORCH -->|step each tick| ENV[Environment Model]
    ENV -->|EnvironmentState| ORCH
    ORCH -->|scheduled Commands| GS[Ground Station]
    ORCH -->|fault schedule| FI[Fault Injector]
    ORCH -->|"connect, reset(seed), apply_environment(EnvironmentState),<br/>inject(TargetFault), advance(dt_us), close"| TGT{{TestTarget interface}}

    GS -->|uplink Packet| RF[RF Channel Model]
    RF -->|"send(frame bytes)"| TGT
    TGT -->|"receive(): frame bytes"| RF
    RF -->|downlink Packet| GS
    GS -->|decoded Telemetry, events| ORCH

    TGT --- SIL[SIL: Python spacecraft model]
    TGT --- HIL[HIL: bridge to MCU flight software]

    FI -.-> RF
    FI -.-> GS
    FI -.->|"TargetFault via inject()"| TGT

    ORCH --> REP[Reporting: results, telemetry, run.json]
```

Typed messages (`Command`, `Telemetry`, `Packet`, `EnvironmentState`, `TargetFault`) flow between components. Only raw frame bytes cross the TestTarget boundary: the RF channel unwraps a `Packet` to its frame before `send()`, and wraps each frame from `receive()` in a new `Packet`.

The **TestTarget boundary** is the only place where SIL and HIL differ. Everything above it (orchestrator, ground station, RF channel, fault injection, reporting) is shared.

### 3.1 SIL and HIL paths

Below the boundary, the two targets differ only in how they implement `TestTarget`:

```mermaid
flowchart LR
    SHARED["Shared: Orchestrator,<br/>Ground Station, RF Channel"] --> TT{{TestTarget}}
    TT --> SILT[SilTarget]
    TT --> HILT[HilTarget bridge]

    subgraph SILPATH [SIL path: in-process, simulated time]
        SILT --> SIM["Python spacecraft sim<br/>Power, Thermal, Attitude,<br/>Payload, Comms, Flight Computer"]
    end

    subgraph HILPATH [HIL path: real hardware, real time]
        HILT -->|RF-path frames over serial| MCU["MCU flight software"]
        HILT -->|sensor-input channel| MCU
        HILT -->|test-control channel| MCU
        HILT -->|reset line| MCU
    end
```

| | SIL | HIL |
|---|---|---|
| Spacecraft model | Python subsystems | Firmware on the MCU |
| Environment input | Subsystems read `EnvironmentState` directly | Bridge serializes it onto the sensor-input channel |
| Target faults | Handled inside the simulation | Test-control channel; physical reset line for MCU reset |
| Time | Simulated, instant | Real time, deadline-paced |
| Determinism | Bit-for-bit reproducible | Repeatable, not deterministic |

## 4. Components

| Component | Responsibilities | Explicitly not responsible for |
|---|---|---|
| **Test Orchestrator** | Load scenarios, own the simulated clock and the RNG factory, step the environment model, drive the run loop in the fixed per-tick order, apply the fault schedule, evaluate assertions, record seeds and run IDs, emit results | Spacecraft behavior, RF math, packet decoding, environment physics |
| **Environment Model** | Produce an `EnvironmentState` each tick from the scenario, simulated time, and its seeded random streams: sunlit or eclipse, thermal input, sensor noise or bias, battery-condition overrides | How the spacecraft responds to the environment, RF link effects, delivering state to the target (the orchestrator calls `apply_environment()`) |
| **TestTarget** | Uniform bytes-in/bytes-out interface to the spacecraft-under-test: reset, accept frames, produce frames, accept environment state and target faults, advance time, declare capabilities | Knowing about scenarios, ground station, or RF |
| **SIL target (spacecraft model)** | Python spacecraft model: Power, Thermal, Attitude, Payload, Comms, Flight Computer; modes BOOT, NOMINAL, SCIENCE, DOWNLINK, SAFE, FAULT. Decodes uplink frames, encodes downlink frames, steps instantly on `advance()` | Link quality, pass geometry, generating its own environment |
| **HIL target (bridge)** | Bridge to an MCU over serial/USB: carries RF-path frames, serializes `EnvironmentState` onto the sensor-input channel, delivers faults on the test-control channel or the physical reset line, paces `advance()` in real time, flashing hooks, watchdog observation | Mission logic (that lives in firmware) |
| **MCU flight software (HIL spacecraft)** | Mission logic on real hardware: modes, command handling, telemetry, framing and CRC, watchdog, safe mode, reset recovery; reads sensor inputs and test-control messages from the bridge | Physics and environment (supplied by the bridge), link effects, knowing it is under test beyond the test-control channel |
| **RF Channel Model** | Attach link state to each packet (elevation, range, Doppler, SNR, loss probability, latency); drop, delay, or corrupt packets accordingly | Decoding, spacecraft state |
| **Ground Station** | Pass state (AOS/LOS), radio control, command uplink, packet decoding, station identity, console output. A pure component: simulated time, pass geometry and downlink packets in; uplink packets and events out (ADR-0010, section 4.2) | Orbital truth, fault scheduling, calling the link or the target |
| **Fault Injector** | Apply reusable faults at defined hook points on schedule | Deciding expected behavior (scenarios assert that) |
| **Reporting** | Persist telemetry, logs, per-run results, campaign summaries | Execution |

### 4.1 Spacecraft subsystems (SIL)

Each subsystem of the Python spacecraft model implements the `Subsystem` protocol in `pocketsat.spacecraft.base`: `reset(rng)` with the run's `RngFactory` (subsystems request their own named streams, such as `spacecraft.power.noise`), `step(dt_us, env, controls)` in integer microseconds, and `snapshot()` returning a frozen dataclass. A `SubsystemStack` steps them in one fixed order, defined only in `STEP_ORDER`:

1. **Power**: bus state first; every other subsystem runs on it.
2. **Thermal**: heat from this tick's electrical loads and the environment.
3. **Attitude**: pointing, which the payload and radio depend on.
4. **Payload**: collects data given the current pointing and power.
5. **Comms**: last, so it can transmit what earlier subsystems produced this tick.

The stack's `snapshot()` returns a `SpacecraftState` holding every subsystem's snapshot in that order, for telemetry and for other subsystems to read. Subsystems read each other through a `SnapshotBoard` (#85): the stack publishes each subsystem's snapshot immediately after it steps, so an earlier subsystem is read as of the current tick and a later one as of the previous tick (ADR-0004 §3). A reading subsystem receives the board, as the read-only `SnapshotReader`, when it is constructed; the `Subsystem` protocol is unchanged. See `docs/spacecraft.md`. Changing the order changes recorded behavior and requires a new ADR (ADR-0003 §2).

#### Settings and starting state (ADR-0005)

Each subsystem is built with two records from `pocketsat.spacecraft.config`, and `reset(rng)` returns to them; the `Subsystem` protocol is unchanged.

- **Settings** (`SpacecraftConfig`: `PowerConfig`, `ThermalConfig`, `AttitudeConfig`, `PayloadConfig`, `CommsConfig`) describe what the spacecraft is. `NOMINAL_CONFIG` is the nominal set and `STRESSED_CONFIG` the stressed set, both from the power and thermal budget (#72).
- **Starting state** (`SpacecraftInitialState`: `PowerInitial`, `ThermalInitial`, `AttitudeInitial`, `PayloadInitial`) describes where it starts. Values are validated and are plain values, never random. Communications has no starting record.

Scenarios supply both when the target is created (`SilTarget(config=..., initial=...)`), not through `TestTarget.reset()`, and `reset(seed)` returns to exactly that. Single values can be changed on top of a named set with `dataclasses.replace()`. The flight computer always starts in BOOT. A HIL target that can't honor starting conditions makes such a scenario fail up front.

#### Controls from the flight computer (ADR-0004)

The flight computer commands subsystems through one frozen `SpacecraftControls` record per tick (`pocketsat.spacecraft.controls`), which `SubsystemStack.step` passes to every subsystem. It is built from per-subsystem records plus fault overrides:

| Record or field | Read by | Meaning |
|---|---|---|
| `PayloadControls(enabled, release_through_chunk_id)` | Payload | Acquisition on/off; release stored chunks up to an ID |
| `RadioControls(mode)` | Comms | `OFF`, `RX_ONLY`, or `RX_TX` (full duplex) |
| `AttitudeControls(enabled)` | Attitude | Attitude control on/off |
| `frozen_sensors` | Power, thermal, attitude | Fault override from `sensor_freeze` |
| `extra_load_w` | Power | Fault override from `battery_drain` |
| `radio_traffic` | Comms | `RadioTraffic(sent_bytes, uplink_lost_count, outbound_suppressed_count)`: the previous tick's radio traffic, filled by `SilTarget` (ADR-0007); the flight computer leaves it at zero |

The defaults (payload off, radio `RX_TX`, attitude control on, no overrides) are a test convenience; after a reset, the flight computer's BOOT controls apply to tick 0. Subsystems never read the mode, and each reads only its own record and the overrides that concern it. `SilTarget` merges fault overrides into the controls in one place, with precedence fault > flight computer.

**The flight computer is not part of `STEP_ORDER`.** It always runs after all subsystems. ADR-0003's step 6, `advance(dt_us)`, expands to:

- a. Merge the flight computer's tick N-1 controls with the active fault overrides and the tick N-1 radio traffic (ADR-0007).
- b. Subsystems step in `STEP_ORDER` with the merged controls.
- c. The flight computer decodes queued uplink, executes commands, and sends ACK/NACK.
- d. The flight computer evaluates flags and state and updates the mode.
- e. The flight computer emits telemetry if due.
- f. The flight computer produces controls for tick N+1.

Steps c to f are one call, `pocketsat.flight.FlightComputer.step(uplink_frames, readings, now_us)` (#101), which runs six fixed phases in order: decode uplink, execute commands (step c), evaluate flags, update mode (step d), emit telemetry and, in DOWNLINK, DATA (step e, #55, #56), and produce controls (step f, the single controls function, `controls_for_mode()`, which also carries the downlink session's chunk release, #56). Its input is the subsystems' readings only (`SpacecraftReadings`, taken from `SpacecraftState`), and it returns a `FlightComputerOutput`: the downlink frames delivered in the tick, the next tick's controls, the bytes transmitted (`sent_bytes`) and the per-tick counts `SilTarget` passes on in `RadioTraffic` (ADR-0007), plus, for tests and run records, the aborted-frame count, the frame in transmission and whether a RESET reboot is pending (ADR-0008). The flight computer's outbound queue is the radio driver's transmitter (ADR-0008): at most one frame in transmission, carried across ticks when a tick is too short for it, and delivered in the tick its last byte goes out; at the default 100 ms tick every frame fits and is sent whole, as before. `FlightComputer.reset()` returns BOOT's controls for tick 0, and `reboot()` is the RESET path shared with `forced_reset`. BOOT lasts a configured duration (default 5 s) before `BOOT_COMPLETE`; the RESET command is applied in step d, after its ACK was queued in step c, so the ACK goes out in the RESET tick and BOOT's controls apply from the next (#49, `docs/spacecraft-modes.md`). At ticks shorter than one frame's airtime the reboot waits until the RESET ACK has been transmitted (ADR-0008 §6a).

So commands act one tick later and faults act on the same tick. Telemetry at tick N can show a new mode alongside subsystem state produced under the previous controls; that one-frame lag is correct.

| Chain | Latency (100 ms default tick) |
|---|---|
| Command → ACK | same tick (every whole-frame tick; at ticks shorter than one frame's airtime, after the frame in transmission and the ACKs ahead of it, ADR-0008 §5) |
| RESET command → reboot | step d of the RESET tick (at shorter ticks, of the tick the RESET ACK's last byte goes out, ADR-0008 §6a) |
| Command → physical effect | +1 tick |
| Effect → power sees the draw | +1 tick (downstream read) |
| Fault → effect | 0 ticks |
| Byte transmitted → comms reports `previous_tick_sent_bytes` | +1 tick |
| Byte transmitted → power sees its transmit energy | +2 ticks |
| Uplink lost or outbound suppressed → comms' count | +1 tick |

**Radio traffic (ADR-0007, #98).** Comms reads nothing, so each tick's radio traffic (wire bytes sent, uplink frames lost, outbound frames suppressed) reaches it as a `RadioTraffic` record that `SilTarget` places in `controls.radio_traffic` at step a of the next tick. Comms checks the record against its own previous tick (bytes within that tick's capacity, none while the transmitter was off, no lost uplink while the receiver was on) and raises `ValueError` on a violation, a simulator bug, never clipped. It reports tick N's bytes as `previous_tick_sent_bytes` in tick N+1, adds the counts to its running totals (`uplink_lost_count`, `outbound_suppressed_count`, since `reset(seed)`), and charges the bytes in that tick's `transmit_power_w`, so power sees the transmit energy in tick N+2. The flight computer's consistency check bounds `previous_tick_sent_bytes` by the previous tick's capacity (#48). These timings are SIL properties, asserted in `tests/sil/test_radio_traffic_sil.py`, never in the contract suite. See [ADR-0007](adr/0007-radio-traffic-input-to-comms.md).

#### The SIL target (#59)

`pocketsat.targets.sil.SilTarget` puts the five subsystems (one shared `SnapshotBoard`) and the flight computer behind `TestTarget`. It is built with `SilTarget(config=..., initial=..., tick_us=...)`, and `reset(seed)` rebuilds every subsystem and a new flight computer from those, with a new `RngFactory(seed)`, simulated time 0, and BOOT's controls for tick 0.

- `advance(dt_us)` runs `dt_us // tick_us` ticks, each steps a to f above; `dt_us` must be a multiple of the tick (events are quantized to ticks before a run, ADR-0003), and a partial tick raises `ValueError`. The flight computer is called with the time at the end of the tick.
- Uplink queued by `send()` arrives in the next tick. It reaches the flight computer only if comms' receiver is on after step b; otherwise it is lost (not queued) and counted. Received frames that are not valid wire frames are dropped and counted, and never raise.
- Step a is one merge function, `SilTarget._merge_controls()`. It applies the fault overrides (#60, below) and the previous tick's radio traffic (#98). With no fault active and no traffic to hand over it passes the flight computer's controls through unchanged.
- Each tick is described by a `SilTick` record: the merged controls next to the `SpacecraftState` they produced, the uplink delivered, the undecodable count, the downlink, the next controls, and the tick's traffic (`TickTraffic`: bytes sent, uplink lost, outbound suppressed). `TickTraffic` has `RadioTraffic`'s fields and is handed to comms as the next tick's `controls.radio_traffic`. It also records the active override faults, whether a `forced_reset` held or rebooted the flight computer, and the uplink dropped while it was held.

#### SIL target faults (#60)

`SilTarget` declares `forced_reset`, `sensor_freeze`, `transmitter_off`, and `battery_drain` in `capabilities.supported_faults`. Any other type raises `UnsupportedFaultError` (ADR-0002 §4), and invalid parameters raise `ValueError` at `inject()`.

| Fault | Parameters | Effect |
|---|---|---|
| `transmitter_off` | none | The merge downgrades `radio.mode` from `RX_TX` to `RX_ONLY` (`OFF` and `RX_ONLY` are left alone). The capacity is 0, so the flight computer suppresses and counts its outbound frames by its ordinary rule; `SilTarget` adds no suppression path (ADR-0007 §5). |
| `sensor_freeze` | `subsystem`: `power`, `thermal`, or `attitude` (default all) | The merge adds the subsystems to `frozen_sensors` (ADR-0004 §8). |
| `battery_drain` | `load_w`: watts, finite, > 0 (required) | The merge sets `extra_load_w` to the sum of the active drains. `battery_soc_override` still wins (ADR-0004 §11). |
| `forced_reset` | none | The flight computer is held in reset for `duration_us` (`None` or 0: a momentary pulse), then rebooted through `FlightComputer.reboot()`. Subsystem physical state is never touched (ADR-0004 §9). |

- **Timing.** `inject()` records the fault at the current simulated time, the start of the next tick, so a fault injected before tick N acts in tick N (faults act on the same tick, ADR-0004 §2). A fault injected at `t` with `duration_us = d` is active in the ticks that start in `[t, t + d)`, then released by the merge function; `None` lasts until `reset(seed)`. Faults survive the RESET command and `forced_reset`; only `reset(seed)` clears them.
- **Overlap.** Frozen sensors are the union, drains add up, and `transmitter_off` holds while any instance is active. Each fault is released on its own expiry.
- **Held in reset.** While held, the flight computer is not stepped: no command handling, no telemetry, no new controls. Subsystems keep stepping under the controls in force when the reset began, still merged with the active faults. Uplink heard by the receiver is dropped (no software is running to take it) and counted in `SilTick.uplink_dropped_in_reset_count`. `reboot()` is called once, at the start of the first tick that starts at or after the end of the hold, with that tick's start time (the end of the hold itself, since scenario durations are quantized to ticks), so uptime and the boot duration (#49) count from leaving reset; the flight computer then steps as usual and produces BOOT's controls at step f. A `forced_reset` injected while one is pending extends the hold to the later end, and the two make one reboot.

#### SIL target contract and determinism tests (#61)

`SilTarget` is registered in the `TestTarget` contract suite (`tests/contract/`) next to `EchoTarget`, with the real flight computer and its default settings, PING as the stimulus, and one valid sample per supported fault; the HIL case is a skipped placeholder until Phase 7. `tests/sil/test_sil_determinism.py` drives the real flight computer the way the orchestrator will (environment sampled at an orchestrator-side `SimClock`, applied before every `advance`) through a script of every command, malformed and undecodable uplink, and all four faults. It checks byte-identical downlink and identical `SilTick` records for the same seed over 10,000 ticks (slow), different sensor noise for a different seed, and that `reset(seed)` in the middle of a run reproduces a fresh target's run.

#### Snapshot contracts (#76)

Every subsystem's snapshot is defined up front in `pocketsat.spacecraft.snapshots`, so subsystems depend on the contract and not on each other's implementation. Following ADR-0004 §7, each snapshot (`PowerSnapshot`, `ThermalSnapshot`, `AttitudeSnapshot`, `PayloadSnapshot`, `CommsSnapshot`) holds a **truth** record (`PowerTruth`, ...) that physics reads and a **readings** record (`PowerReadings`, ...) that decisions and telemetry read. Payload and comms have no sensors, so their readings always equal their truth. Subsystems read each other only through `SpacecraftState`: one earlier in `STEP_ORDER` as of the current tick, one later as of the previous tick (#36). The fields, the table of cross-subsystem reads, and the shared test fakes (`pocketsat.spacecraft.fakes`) are described in [spacecraft.md](spacecraft.md). A subsystem ticket adds fields only by extending the contract in the same change.

#### Naming and units convention

This convention applies to every record dataclass in `pocketsat`: snapshots, controls, settings and starting state, `EnvironmentState`, and the Phase 0 message types. Existing Phase 0 field names are kept as they are. A test (`tests/unit/test_naming_convention.py`) checks every numeric (`int` or `float`) field of every record dataclass; non-numeric fields (booleans, enums, bytes, strings, collections, nested records) are exempt. Adding a suffix or an allowlist entry means updating this section in the same change.

- **Names** are snake_case and end in a unit suffix:

  | Suffix | Unit |
  |---|---|
  | `_v` | volts |
  | `_a` | amperes |
  | `_w` | watts (power) |
  | `_wh` | watt-hours (energy) |
  | `_c` | degrees Celsius |
  | `_deg` | degrees (angle) |
  | `_dps` | degrees per second |
  | `_bytes` | bytes |
  | `_us` | microseconds |
  | `_ms` | milliseconds |
  | `_s` | seconds |
  | `_km` | kilometres |
  | `_hz` | hertz |
  | `_db` | decibels |

- **Rates** combine a unit with `_per_s` and so end in `_s` (for example `data_rate_bytes_per_s`, bytes per second).
- **Per-degree quantities** combine a unit with `_per_c` and so end in `_c` (#38): `_j_per_c` is joules per °C (a heat capacity, for example `battery_heat_capacity_j_per_c`) and `_w_per_c` is watts per °C (a thermal conductance, for example `battery_conductance_w_per_c`).
- **Numbers without a unit** are IDs (`_id`), counts (`_count`), or on the allowlist:
  - named fractions, kept in 0..1: `soc`, `buffer_fill`, `sensor_noise_scale`, `battery_soc_override`, `loss_probability`, the power flag thresholds `low_battery_soc`, `low_battery_clear_soc`, `critical_battery_soc`, `critical_battery_clear_soc` (#36), and the thermal dissipation split `battery_dissipation_fraction` (#38)
  - existing unitless numbers: `sequence`, `version`, `schema_version`, `master_seed`
  - counts of frames, named as their ADR names them: `max_held_ack_frames` (`OutboundConfig`, ADR-0008 §5)
- **Fractions** are named for what they are and kept in 0..1 (for example `soc`, `buffer_fill`), never percentages.
- **Flags** are `bool` and live only on readings records. Their names are the `TelemetryFlags` member names (#54): `low_battery`, `critical_battery`, `over_temp`, `under_temp`. The contract owns the names (`READINGS_FLAGS`) and #54's enum matches them; adding a readings flag means reserving a bit in #54's flag table in the same change (in `docs/protocol.md`, "Flag bits"). A boolean that describes equipment rather than a decision (for example `heater_on`, `receiver_on`) is a physical state, not a flag, and may sit on a truth record.
- **States** are `enum.Enum` types defined in the contract (`AttitudeState`, `PayloadState`; the radio mode reuses `RadioMode` from the controls).
- **Power draws** that another subsystem reads are `_w` fields on the truth record.
- **Sign conventions:** battery current is positive when charging; power draws (`_w` loads) are never negative; solar generation is never negative; net battery power is generation minus total load (`PowerTruth.net_power_w`).

### 4.2 Ground station (ADR-0010)

`pocketsat.groundstation` (#152) is shared infrastructure above the `TestTarget` boundary. `GroundStation` never calls the target, the link or a clock; the run loop (`pocketsat.orchestrator.RunLoop`, #167, section 8) moves packets between them. It is built with a frozen, validated `StationConfig` (callsign, location, elevation mask, nominal uplink and downlink frequencies in integer Hz, command timeout and retry count, identification interval; `DEFAULT_STATION_CONFIG`), and `reset(rngs)` returns to it, as for the spacecraft (ADR-0005).

The station is called twice per tick, so it fits the step order of section 8 without adding a tick of latency either way:

- `submit(command)` at step 3 queues a `Command` and returns a `CommandRef`, which names the command across all its attempts;
- `begin_tick(now_us, geometry)` at steps 3 and 4 (tick start) updates pass state, handles timeouts and retries, and returns `Uplink(packets, events)`;
- `end_tick(now_us, downlink)` at steps 8 and 9 (tick end) decodes the downlink in arrival order and returns the events.

Everything the station observes is an event (`StationEvent`: AOS/LOS, commands sent, ACKed, NACKed, timed out and failed, unmatched ACKs, telemetry and DATA received, rejected frames, sequence gaps, spacecraft reboots, radio state, identification), a frozen record with `time_us`. The console and assertions read only events and the telemetry store. The callsign never goes on the wire (ADR-0010 §9). RESET is never retried automatically, because a retry after a lost ACK would reboot the spacecraft twice (ADR-0010 §2). Behaviour arrives ticket by ticket (#154 to #164); see [groundstation.md](groundstation.md).

## 5. Message types

Typed, immutable messages cross every boundary except the target boundary, which carries raw bytes (see section 6).

- **Command** — ground-originated request (`PING`, `SET_MODE`, `BEGIN_DOWNLINK`, `ENTER_SAFE_MODE`, `RESET`) with ID and payload. Encoded into a frame by the ground station.
- **Telemetry** — timestamped spacecraft state: mode, power, thermal, attitude, payload status, counters. Decoded from a frame by the ground station.
- **Frame** — the encoded wire unit (`bytes`): sync, version, type, sequence, length, payload, CRC-16. The same format is implemented in Python and in MCU firmware. See ADR-0002 and `docs/protocol.md`.
- **Packet** — a frame plus link-state attributes (elevation, range, Doppler, SNR, loss probability, latency) attached by the link (the ideal link in Phase 2, the RF channel from Phase 3). The latency is `latency_us`, integer microseconds like every simulated time (ADR-0010 §8). Corruption faults mutate the frame bytes, and the CRC catches them in real code paths.
- **EnvironmentState** — per-tick inputs produced by the orchestrator-side environment model (`pocketsat.environment`): `sunlit` (bool, default `True`), `ambient_temp_c` (default 20.0), `sensor_noise_scale` (multiplier on each subsystem's nominal sensor noise, default 1.0), and `battery_soc_override` (0..1, default `None`). The defaults describe a nominal environment. `NominalEnvironment` produces a repeatable sunlit/eclipse cycle from simulated time, with orbit period and eclipse fraction as parameters. Its ambient temperature is `ambient_temp_c` in sunlight (default 20 °C) and `eclipse_ambient_temp_c` in eclipse (default -20 °C, set by the power and thermal budget, #72), switching exactly at the sunlit/eclipse boundaries. The step change is deliberate: the thermal model's time constant smooths it, and the battery survival heater (#38) cycles during each eclipse.
- **TargetFault** — a fault delivered to the target (type, parameters, duration).
- **PassGeometry** — the spacecraft's azimuth, elevation, range and range rate as seen from the station (`pocketsat.environment.geometry`). Orchestrator-side world truth, one record per tick, given to the link (visibility, link attributes) and the station (its pass prediction). It is not part of `EnvironmentState`, so it never crosses the `TestTarget` boundary (ADR-0010 §6). Its model is ADR-0011's (#159): `OrbitGeometry` (`pocketsat.environment.orbit`, #160), a circular orbit over a rotating spherical Earth sharing `NominalEnvironment`'s orbit period, placed by orbital elements or by a pass anchor (`OrbitGeometry.with_pass(max_elevation_deg, at_us)`), with pass prediction by stepping (`next_pass`). It uses the full-circle portable helpers of ADR-0006 as amended by ADR-0011 (`portable_sincos_turns`, `portable_atan2`, `portable_db`).
- **Station events** — the ground station's output (`StationEvent`, section 4.2).

## 6. The TestTarget interface

Defined in ADR-0002, with the `advance` signature amended by ADR-0003:

```python
@dataclass(frozen=True)
class TargetCapabilities:
    deterministic: bool              # SIL True, HIL False
    real_time: bool                  # SIL False, HIL True
    supported_faults: frozenset[str]

class TestTarget(Protocol):
    capabilities: TargetCapabilities

    def connect(self) -> None: ...
    def reset(self, seed: int) -> None: ...
    def send(self, frame: bytes) -> None: ...               # uplink into target
    def receive(self) -> list[bytes]: ...                   # downlink frames produced since last call
    def apply_environment(self, env: EnvironmentState) -> None: ...
    def inject(self, fault: TargetFault) -> None: ...
    def advance(self, dt_us: int) -> None: ...              # integer microseconds (ADR-0003)
    def close(self) -> None: ...
```

Notes:

- **Scope of "target."** The target is the spacecraft side only. The ground station and RF channel are shared infrastructure, which is why the same scenario can run on SIL or HIL.
- **Bytes at the boundary.** The target sees only frames. This keeps HIL honest (it is a wire) and makes byte-level corruption faults meaningful.
- **Environment.** The environment model lives on the orchestrator side. In SIL the subsystems read `EnvironmentState` directly. In HIL the bridge serializes it into sensor-input frames on a dedicated channel to the MCU.
- **Target faults.** Delivered through `inject()`. In HIL they travel over a test-control channel separate from the RF-path command stream, and MCU reset uses a physical reset line. Each target declares supported fault types in `capabilities`; a scenario requesting an unsupported fault fails up front unless the fault is marked `optional`.
- **No receive timeout.** `receive()` drains frames produced so far. In HIL, `advance(dt_us)` waits real time and drains the serial buffer.

## 7. Time and determinism (ADR-0003)

- **Fixed-tick lockstep.** The orchestrator runs a fixed-tick loop. Simulated time is an integer number of microseconds held by a `SimClock`; there is no floating-point time in the simulation. The default tick is 100 ms and is overridable per scenario. Scheduled events are quantized to tick boundaries when a scenario loads.
- **Fixed step order.** Every tick runs the same ten steps in the same order (see section 8). Changing that order changes recorded behavior and requires a new ADR.
- **Named random streams.** Each run has one master seed. Every random consumer (`rf.loss`, `rf.jitter`, `env.sensor_noise`, and so on) requests a named stream from an `RngFactory`, seeded from the master seed and the stream name. Adding a new consumer does not change the values seen by existing ones. Run *i* of a campaign gets its own derived seed, so one failure can be replayed without rerunning the campaign.
- **No wall-clock in the simulation.** Wall-clock time appears only in the run record's metadata (`run_id`, `started_utc`).
- **Portable arithmetic (ADR-0006).** Simulation code uses only operations that IEEE 754 rounds identically everywhere (`+ - * /`, `sqrt`), so results are byte-identical on macOS and Linux. No `math.exp`/`log`/`sin`/`cos`, no float `**`, and no `random.gauss`; noise comes from `portable_normal`, and the clamped cosine from `portable_cos_deg`. The determinism guard test enforces this, and CI runs the suite on both platforms.
- **Run record.** Every run writes a `run.json` containing the scenario name and hash, master and per-stream seeds, tick size, target and capabilities, git SHA with a dirty flag, and a dependency lock hash. A `pocketsat replay run.json` command, planned for Phase 6 and not yet implemented, will rerun a recorded SIL run and check for identical results.
- **SIL vs HIL.** SIL steps the model instantly and is bit-for-bit reproducible. HIL paces each tick against a real-time deadline; it is repeatable but not deterministic, so HIL also logs measured tick jitter and raw serial timestamps.

## 8. Run lifecycle

```mermaid
sequenceDiagram
    participant O as Orchestrator
    participant G as Ground Station
    participant R as RF Channel
    participant T as TestTarget

    O->>O: Load scenario YAML, quantize events to ticks, resolve seed, create run_id
    O->>T: connect()
    O->>T: reset(seed)
    loop each tick until scenario end
        O->>O: 1. Activate or expire scheduled faults (inject() for target faults)
        O->>O: 2. Step environment model
        O->>G: 3. Issue scheduled commands
        G->>R: Encoded uplink frames
        R->>T: 4. send(frame) for due uplink packets
        O->>T: 5. apply_environment(env)
        O->>T: 6. advance(dt_us)
        Note over T: Step 6 expands to steps a to f (ADR-0004, section 4.1)
        T->>R: 7. receive() downlink frames
        R->>G: 8. Deliver due downlink packets
        G->>O: 9. Decoded telemetry and events
        O->>O: 10. Evaluate due assertions, record tick
    end
    O->>O: Evaluate assertions
    O->>O: Write run.json and telemetry artifacts
    O->>T: close()
```

**The run loop today (#167, ADR-0010 §7).** `pocketsat.orchestrator.RunLoop` runs the per-tick steps above with its own `SimClock` and one master seed: the target gets the seed in `reset(seed)`, the station and the link an `RngFactory` built from it. Step 2 samples the environment model (default `NominalEnvironment`) and, when one is given, the pass geometry model; the one `PassGeometry` of the tick goes to both the link and the station (ADR-0010 §6). Step 3 issues the commands the caller scheduled (`RunLoop.schedule(at_us, command)`, issued at the first tick starting at or after `at_us`) and calls `begin_tick`; step 4 calls the link every tick, packets or not, and `send()`s the frames it delivers; steps 7 and 8 pass `receive()` through the link to `end_tick`; step 9 collects the events, and the station's telemetry and data stores hold what was decoded. Step 1 (faults) and step 10 (assertions) are no-ops until Phases 4 and 5, which add scenario loading, the fault schedule, assertions and the run record to this loop rather than replacing it. It imports no concrete target (a unit test checks the imports). Its API is in [groundstation.md](groundstation.md#the-run-loop).

## 9. Fault injection hook points

| Hook point | Example faults |
|---|---|
| RF channel | Packet loss, corruption, latency, jitter, interference, full outage, frequency offset |
| Ground station | Station failure/restart, Doppler tracking error, stale session |
| Target | MCU reset, radio/transmitter failure, sensor freeze, battery depletion, thermal excursion |

Each fault is a declarative object (type, parameters, start, duration) so it can be scheduled from YAML and reused across scenarios.

## 10. Scenario model (Phase 5 preview)

A scenario declares initial state, pass geometry, scheduled commands, scheduled faults, and assertions, for example:

```yaml
name: low_elevation_pass
target: sil
seed: 42
pass:
  max_elevation_deg: 12
  duration_s: 420
commands:
  - at: 30
    send: PING
faults:
  - type: packet_loss
    at: 100
    duration: 60
    probability: 0.4
assert:
  - telemetry_received_min: 5
  - mode_never: FAULT
```

The schema is formalized in Phase 5. The orchestrator interprets scenarios, so authoring a new test requires no Python.

## 11. Repository mapping

| Component | Package |
|---|---|
| Orchestrator (the run loop `RunLoop`, #167) | `pocketsat.orchestrator` |
| TestTarget, SIL, HIL | `pocketsat.targets` |
| Message types (`Command`, `Telemetry`, `Packet`) | `pocketsat.messages` |
| Frame encode/decode, CRC | `pocketsat.frame` |
| `SimClock`, `RngFactory` | `pocketsat.core` |
| Environment model (`NominalEnvironment`) | `pocketsat.environment` |
| Spacecraft model | `pocketsat.spacecraft` |
| Flight computer (modes: [spacecraft-modes.md](spacecraft-modes.md)) | `pocketsat.flight` |
| Ground station (`GroundStation`, `StationConfig`, events) | `pocketsat.groundstation` |
| Mission console (`MissionConsole`, #165) | `pocketsat.groundstation.console` |
| Link protocol, ideal link (`Link`, `IdealLink`, #153) | `pocketsat.link` |
| Pass geometry record (`PassGeometry`) | `pocketsat.environment.geometry` |
| Pass geometry provider (`OrbitGeometry`) | `pocketsat.environment.orbit` |
| RF channel | `pocketsat.rf` |
| Fault injection | `pocketsat.faults` |
| Scenario DSL | `pocketsat.scenarios` |
| Campaigns | `pocketsat.campaigns` |
| Reporting, run record | `pocketsat.reporting` |

## 12. Decisions

| Question | Status |
|---|---|
| Does the HIL environment/sensor feed live inside `TestTarget` or a separate interface? | Decided in ADR-0002: separate `Environment` model, delivered via `apply_environment()` |
| Packet wire format shared by Python and firmware | Decided in ADR-0002: fixed header, CRC-16/CCITT-FALSE |
| How target-side faults are delivered | Decided in ADR-0002: `inject()` with declared capabilities; HIL uses a test-control channel and a reset line |
| Tick size and scheduling model for the run loop | Decided in ADR-0003: fixed 100 ms default tick, integer microsecond time, fixed ten-step order |
| Run ID and seed record format | Decided in ADR-0003: `run.json` with named, derived seed streams |
| Field-level payloads on the wire (commands, ACK/NACK, telemetry, DATA) | Recorded in ADR-0009 (Accepted, #65): protocol version 1 as implemented in Phase 1; details in [protocol.md](protocol.md) |
| Ground station structure, link, pass geometry placement, Phase 2 run loop, `Packet` time unit, station identity | Decided in [ADR-0010](adr/0010-ground-station-architecture.md) (Accepted, #151): a pure station called twice per tick, a `Link` protocol, `PassGeometry` off the target boundary, `latency_us`, callsign off the wire |
| Pass geometry model, portable trigonometry, decibels without `log10`, eclipse | Decided in [ADR-0011](adr/0011-pass-geometry.md) (Accepted, #159): a circular orbit over a rotating Earth, placeable by a pass anchor; scenarios assert pass duration rather than set it; `math.frexp` plus a series for decibels (amends ADR-0006); eclipse stays time-based with a shared orbit period |

## 13. Out of scope for v1

SDR signal path, extensive physical sensors, sophisticated orbital mechanics, real-satellite validation, Kubernetes, anomaly detection. See the [roadmap's scope boundary](roadmap.md#scope-boundary).
