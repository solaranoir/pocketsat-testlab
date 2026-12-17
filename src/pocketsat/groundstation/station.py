"""The ground station (ADR-0010 §1, §2).

:class:`GroundStation` is a pure component: it never calls the target, the link or a
clock. Each tick the run loop calls it twice, matching the tick order of
``docs/architecture.md`` §8: :meth:`~GroundStation.begin_tick` before the target
advances (steps 3 and 4: pass state, timeouts, uplink) and :meth:`~GroundStation.end_tick`
after it (steps 8 and 9: decoding). Commands are queued with
:meth:`~GroundStation.submit` at step 3.

This module is the framework (#152). The behaviour arrives ticket by ticket, and each
stub below names its ticket: radio control (#164). Uplink encoding (#154), downlink
decoding (#156), ACK/NACK correlation, timeouts and retries (#155), the telemetry store
(#157), DATA reassembly (#158, the :attr:`~GroundStation.data` store), pass state
(#161, :mod:`pocketsat.groundstation.passes`) and Doppler tuning (#162,
:mod:`pocketsat.groundstation.tuning`) are in.
"""

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Final

from pocketsat.core.clock import check_us
from pocketsat.core.rng import RngFactory
from pocketsat.environment.geometry import PassGeometry
from pocketsat.groundstation.commands import Attempt, CommandTracker
from pocketsat.groundstation.config import DEFAULT_STATION_CONFIG, StationConfig
from pocketsat.groundstation.data import DataStore
from pocketsat.groundstation.downlink import DownlinkDecoder, LinkStatistics
from pocketsat.groundstation.events import (
    Aos,
    CommandAcked,
    CommandFailed,
    CommandNacked,
    CommandRef,
    CommandSent,
    StationEvent,
)
from pocketsat.groundstation.passes import PassState, PassTracker
from pocketsat.groundstation.telemetry import TelemetryStore
from pocketsat.groundstation.tuning import DopplerTuner
from pocketsat.groundstation.uplink import CommandQueue, TransmitGate, always_open
from pocketsat.messages import Command, CommandAck, Packet


@dataclass(frozen=True)
class Uplink:
    """What :meth:`GroundStation.begin_tick` returns.

    Attributes:
        packets: Uplink packets for the link, in transmission order.
        events: Events from the start of the tick (AOS/LOS, timeouts, commands sent).
    """

    packets: tuple[Packet, ...] = ()
    events: tuple[StationEvent, ...] = ()


_NO_UPLINK: Final = Uplink()
"""What :meth:`GroundStation.begin_tick` returns in most ticks: shared, as it is
immutable, to save building one every tick (#167)."""


class GroundStation:
    """An amateur-style ground station: messages in, messages out (ADR-0010 §1).

    Built ready to run, in the state :meth:`reset` returns to.

    Args:
        config: The station's configuration (ADR-0010 §3).
        transmit_gate: Whether the station may transmit at a simulated time (#154).
            Defaults to :func:`~pocketsat.groundstation.uplink.always_open` until radio
            control (#164) supplies one. Must be deterministic (ADR-0003).

    Raises:
        TypeError: ``config`` is not a :class:`StationConfig`, or ``transmit_gate`` is
            not callable.
    """

    def __init__(
        self,
        config: StationConfig = DEFAULT_STATION_CONFIG,
        *,
        transmit_gate: TransmitGate = always_open,
    ) -> None:
        if not isinstance(config, StationConfig):
            raise TypeError(f"config must be a StationConfig, got {config!r}")
        if not callable(transmit_gate):
            raise TypeError(f"transmit_gate must be callable, got {transmit_gate!r}")
        self._config = config
        self._transmit_gate = transmit_gate
        self._clear()

    def _clear(self) -> None:
        """Set every piece of run state to its initial value."""
        self._next_ref_id = 0
        self._uplink = CommandQueue(
            self._config.max_uplink_command_count, self._config.command_expiry_us
        )
        self._commands = CommandTracker(
            self._config.command_timeout_us, self._config.command_retry_count
        )
        self._submitted: dict[CommandRef, Command] = {}
        self._now_us = 0
        self._telemetry = TelemetryStore(self._config.telemetry_retention_count)
        self._data = DataStore(self._config.data_chunk_size_bytes)
        self._downlink = DownlinkDecoder(self._telemetry, ack_handler=self._answer, data=self._data)
        self._passes = PassTracker(self._config.elevation_mask_deg)
        self._tuner = DopplerTuner(
            self._config.uplink_frequency_hz,
            self._config.downlink_frequency_hz,
            self._config.tuning_step_hz,
            self._config.doppler_correction,
        )

    @property
    def config(self) -> StationConfig:
        """The configuration the station was built with."""
        return self._config

    @property
    def telemetry(self) -> TelemetryStore:
        """The decoded telemetry, bounded by ``config.telemetry_retention_count`` (#157).

        Read-only to callers: the downlink decoder fills it in :meth:`end_tick`, and
        :meth:`reset` empties it."""
        return self._telemetry

    @property
    def link_statistics(self) -> LinkStatistics:
        """Downlink statistics since the last reset (#156)."""
        return self._downlink.statistics

    @property
    def pass_link_statistics(self) -> LinkStatistics:
        """Downlink statistics for the current pass (#156). They restart at each AOS
        (#161); with no geometry the whole run is one pass."""
        return self._downlink.pass_statistics

    @property
    def data(self) -> DataStore:
        """The payload data received, reassembled by chunk ID, with its statistics
        (#158). Read it, never write it: only the station's decoder adds chunks."""
        return self._data

    @property
    def pass_state(self) -> PassState:
        """Whether the station is in a pass, its number and maximum elevation (#161)."""
        return self._passes.state

    @property
    def outstanding_commands(self) -> tuple[CommandRef, ...]:
        """Commands sent and waiting for an answer (#155), in reference order. A
        command whose retry is still queued is not listed until the retry goes out."""
        return self._commands.outstanding

    @property
    def unmatched_ack_count(self) -> int:
        """ACK/NACK frames that answered no outstanding attempt since the last reset
        (#155): duplicates, late answers to resolved commands, unknown sequences."""
        return self._commands.unmatched_ack_count

    def reset(self, rngs: RngFactory) -> None:
        """Return to the configured initial state at simulated time 0.

        Args:
            rngs: The run's random streams. The station draws none in Phase 2; Phase 4's
                ground-station faults request streams named ``groundstation.*``.

        Raises:
            TypeError: ``rngs`` is not an :class:`RngFactory`.
        """
        if not isinstance(rngs, RngFactory):
            raise TypeError(f"rngs must be an RngFactory, got {rngs!r}")
        self._clear()

    def submit(self, command: Command, *, due_us: int | None = None) -> CommandRef:
        """Queue a command for uplink (step 3). Nothing is encoded until :meth:`begin_tick`.

        Args:
            command: The command to send.
            due_us: Simulated time from which it may be sent (#154). ``None`` (the
                default) means now: the time of the station's latest
                :meth:`begin_tick` or :meth:`end_tick`, so a command submitted at step 3
                goes out in this tick's :meth:`begin_tick` if the gate is open. A time in
                the past is due immediately.

        Returns:
            The reference that identifies the command in every later event.

        Raises:
            TypeError: ``command`` is not a :class:`Command`, or ``due_us`` is not an
                int or ``None``.
            ValueError: ``due_us`` is negative.
        """
        if not isinstance(command, Command):
            raise TypeError(f"command must be a Command, got {command!r}")
        due = self._now_us if due_us is None else due_us
        check_us("due_us", due)
        ref = CommandRef(self._next_ref_id)
        self._next_ref_id += 1
        self._uplink.add(ref, command, due)
        self._submitted[ref] = command
        return ref

    def begin_tick(self, now_us: int, geometry: PassGeometry | None) -> Uplink:
        """Start a tick (steps 3 and 4): pass state, timeouts and retries, then uplink.

        First, the pass state follows ``geometry`` against the elevation mask: AOS and
        LOS events, and the per-pass link statistics restart at AOS (#161,
        :mod:`pocketsat.groundstation.passes`). In a pass, the radio is tuned for the
        predicted Doppler shift and a :class:`~pocketsat.groundstation.events.RadioTuned`
        event reports it (#162, :mod:`pocketsat.groundstation.tuning`). Then attempts
        unanswered for ``config.command_timeout_us`` time out and their retries are queued (#155,
        :mod:`pocketsat.groundstation.commands`). Then queued commands that are due are
        encoded into COMMAND frames while the transmit gate is open, at most
        ``config.max_uplink_command_count`` per tick, and stale ones expire (#154,
        :mod:`pocketsat.groundstation.uplink`). A stub until its ticket lands: the
        radio's gate (#164).

        Args:
            now_us: Simulated time at the start of the tick.
            geometry: The tick's pass geometry, the station's pass prediction
                (ADR-0010 §6), or ``None`` when no geometry model runs.

        Returns:
            The uplink packets and the events of the start of the tick.

        Raises:
            TypeError: ``now_us`` is not an int, or ``geometry`` is not a
                :class:`PassGeometry` or ``None``.
            ValueError: ``now_us`` is negative or earlier than the previous call.
        """
        self._advance_to(now_us)
        if geometry is not None and not isinstance(geometry, PassGeometry):
            raise TypeError(f"geometry must be a PassGeometry or None, got {geometry!r}")
        # Pass state (#161): AOS/LOS first, so later steps see this tick's pass.
        pass_events = self._passes.update(now_us, geometry)
        if pass_events and isinstance(pass_events[0], Aos):
            self._downlink.start_pass()
        # Doppler tuning (#162): every tick of a pass, after its AOS.
        if geometry is not None and self._passes.state.in_pass:
            pass_events += (self._tuner.tune(now_us, geometry),)
        timeout_events, retries = self._commands.expire(now_us)
        for retry in retries:
            self._uplink.add(retry.command_ref, retry.command, now_us, retry.retry_count)
        packets, uplink_events = self._uplink.transmit(now_us, self._transmit_gate(now_us))
        for event in (*timeout_events, *uplink_events):
            if isinstance(event, CommandSent):
                command = self._submitted[event.command_ref]
                self._commands.sent(
                    Attempt(event.command_ref, command, event.sequence, event.retry_count, now_us)
                )
            elif isinstance(event, CommandFailed):
                self._commands.discard(event.command_ref)
                del self._submitted[event.command_ref]
        if not (packets or pass_events or timeout_events or uplink_events):
            return _NO_UPLINK  # the usual tick: nothing to send, nothing to report
        return Uplink(packets, pass_events + timeout_events + uplink_events)

    def end_tick(self, now_us: int, downlink: Sequence[Packet]) -> tuple[StationEvent, ...]:
        """End a tick (steps 8 and 9): decode the downlink, in arrival order.

        Each packet is decoded by :class:`~pocketsat.groundstation.downlink.DownlinkDecoder`
        (#156): frame-level events first (rejection, sequence gap), then the content
        (telemetry, and a reboot when the boot count went up). Nothing raises for any
        frame bytes. Decoded telemetry is stored in :attr:`telemetry` (#157), each
        ACK/NACK is correlated with its command (#155), and DATA chunks are checked and
        stored in :attr:`data` (#158).

        Args:
            now_us: Simulated time at the end of the tick.
            downlink: Packets delivered by the link this tick, oldest first.

        Returns:
            The events, per packet: frame-level events first, then the content.

        Raises:
            TypeError: ``now_us`` is not an int, or an item of ``downlink`` is not a
                :class:`Packet`.
            ValueError: ``now_us`` is negative or earlier than the previous call.
        """
        self._advance_to(now_us)
        for packet in downlink:
            if not isinstance(packet, Packet):
                raise TypeError(f"downlink items must be Packets, got {packet!r}")
        events: list[StationEvent] = []
        for packet in downlink:
            events.extend(self._downlink.decode(now_us, packet))
        return tuple(events)

    def _answer(self, now_us: int, ack: CommandAck) -> StationEvent:
        """Correlate a decoded ACK/NACK (#155). An answered command's retry, if one is
        still queued, is cancelled."""
        event = self._commands.answer(now_us, ack)
        if isinstance(event, CommandAcked | CommandNacked):
            self._uplink.cancel(event.command_ref)
            del self._submitted[event.command_ref]
        return event

    def _advance_to(self, now_us: int) -> None:
        """Validate and record the simulated time of a call. Time never goes back."""
        check_us("now_us", now_us)
        if now_us < self._now_us:
            raise ValueError(f"now_us went back from {self._now_us} to {now_us}")
        self._now_us = now_us
