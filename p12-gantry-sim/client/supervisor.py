"""Virtual-time driver and ADVANCE/EDGES/LIMIT homing supervisor (SPEC 3.3, 4.2).

The supervisor is one axis host's higher-level command layer:

- `advance()` sends bounded `ADVANCE <us>` chunks and tracks the host clock.
- `edges_dump()` sends `EDGES`, validates the complete sequence/time stream
  and returns the parsed terminal fields.
- `limit()` / `get_limit()` drive and read the host-only logical limit input.
- `home()` runs `HOME` while driving a simulated limit switch from the true
  machine carriage position reconstructed from the STEP edge stream.

Homing advances in checkpoints on a fixed 100 us grid (independent of the
ADVANCE chunk cap) so a switch change is delivered before the next few control
samples and the result is identical for different chunk caps.  The carriage
machine coordinate during homing is nominal (s per STEP, no error model), as
required for the pre-home scan frame (SPEC 3.3).
"""

import re
import time
from dataclasses import dataclass
from fractions import Fraction
from typing import Optional

from sim import scan as sim_scan

from .protocol import ErrReply, OkReply, StatusReply

FAULT_LIMIT_HIT = 0x02
FAULT_PULSE_TOO_SHORT = 0x04
FAULT_HOMING_FAILED = 0x08
BLOCKING_FAULTS = (
    FAULT_LIMIT_HIT | FAULT_PULSE_TOO_SHORT | FAULT_HOMING_FAILED
)

EDGES_RE = re.compile(
    r"EDGES (\d+) now_us=(\d+) seq_next=(\d+) step=([01]) dir=([01]) "
    r"dirinv=([01]) pos=(-?\d+|INVALID) steps=(\d+)"
)
ADVANCE_RE = re.compile(r"ADVANCE now_us=(\d+)")
LIMIT_RE = re.compile(r"LIMIT ([01])")

CHECKPOINT_US = 100
SCAN_ADVANCE_CHUNK_US = 1_000_000


class SupervisorError(Exception):
    """Structural or protocol failure in the virtual-time supervisor."""


class EdgeStreamError(SupervisorError):
    """The EDGES dump violates sequence, time, or edge rules."""


class LimitSwitchError(SupervisorError):
    """The simulated limit switch input failed to follow the scenario."""


@dataclass(frozen=True)
class HomingScenario:
    """Assumed homing limit-switch scenario (SPEC 3.3).

    `initial_machine_mm` is the true machine carriage coordinate before HOME.
    The logical switch asserts when the carriage reaches `switch_mm` in the
    homing direction and releases when it leaves `release_mm`.
    """

    initial_machine_mm: Fraction = Fraction(0)
    switch_mm: Fraction = Fraction(-20, 1000)
    release_mm: Fraction = Fraction(-10, 1000)
    step_mm: Fraction = Fraction(25, 10000)
    homedir: int = -1
    homelimit_steps: int = 70000


DEFAULT_SCENARIO = HomingScenario()


@dataclass(frozen=True)
class EdgeDump:
    """One EDGES dump with validated stream state."""

    edges: tuple
    rising: tuple          # (time_us, direction) for each STEP rising edge
    now_us: int
    seq_next: int
    pos: Optional[int]
    steps: int
    step_level: int
    dirinv: int


@dataclass
class HomingResult:
    """Result of one supervised HOME operation."""

    ok: bool
    status: Optional[StatusReply]
    approach_steps: int
    backoff_steps: int
    final_machine_mm: Fraction
    elapsed_us: int
    edge_count: int
    seq_next: int
    error: Optional[str] = None


class AxisSupervisor:
    """Virtual-time driver and homing/limit supervisor for one axis link."""

    def __init__(self, link) -> None:
        self.link = link
        self.now_us = 0
        self.edges_expected_seq = 0
        self.last_edge_time = None
        self.step_level = 0
        self.limit_asserted = False
        self.dumps = 0

    # -- virtual time ------------------------------------------------------
    def advance_once(self, us: int) -> int:
        if isinstance(us, bool) or not isinstance(us, int) or not (0 <= us <= 0xFFFFFFFF):
            raise SupervisorError(f"ADVANCE amount out of range: {us!r}")
        reply = self.link.request(f"ADVANCE {us}")
        if not isinstance(reply, OkReply):
            raise SupervisorError(f"ADVANCE {us} failed: {reply!r}")
        m = ADVANCE_RE.fullmatch(reply.payload)
        if m is None:
            raise SupervisorError(f"bad ADVANCE reply: {reply.raw!r}")
        now = int(m.group(1))
        if now < self.now_us:
            raise SupervisorError(
                f"host clock moved backwards: {now} < {self.now_us}"
            )
        self.now_us = now
        return now

    def advance(self, us: int, chunk_cap_us: Optional[int] = None) -> int:
        """Advance virtual time in chunks no larger than `chunk_cap_us`."""
        if chunk_cap_us is not None:
            if (isinstance(chunk_cap_us, bool)
                    or not isinstance(chunk_cap_us, int)
                    or chunk_cap_us <= 0):
                raise SupervisorError(
                    f"bad ADVANCE chunk cap: {chunk_cap_us!r}"
                )
        remaining = int(us)
        if remaining < 0:
            raise SupervisorError(f"negative ADVANCE total: {us!r}")
        if chunk_cap_us is None:
            return self.advance_once(remaining)
        while remaining > 0:
            step = min(chunk_cap_us, remaining)
            self.advance_once(step)
            remaining -= step
        return self.now_us

    # -- EDGES -------------------------------------------------------------
    def edges_dump(self) -> EdgeDump:
        start = len(self.link.edges)
        reply = self.link.request("EDGES")
        if not isinstance(reply, OkReply):
            raise SupervisorError(f"EDGES failed: {reply!r}")
        m = EDGES_RE.fullmatch(reply.payload)
        if m is None:
            raise SupervisorError(f"bad EDGES reply: {reply.raw!r}")
        count = int(m.group(1))
        now_us = int(m.group(2))
        seq_next = int(m.group(3))
        step = int(m.group(4))
        dir_level = int(m.group(5))
        dirinv = int(m.group(6))
        pos_text = m.group(7)
        pos = None if pos_text == "INVALID" else int(pos_text)
        steps = int(m.group(8))
        new_edges = tuple(self.link.edges[start:])
        if len(new_edges) != count:
            raise EdgeStreamError(
                f"EDGES count {count} does not match {len(new_edges)} "
                "EDGE lines"
            )
        rising = []
        expected_seq = self.edges_expected_seq
        last_time = self.last_edge_time
        step_level = self.step_level
        for edge in new_edges:
            if edge.seq != expected_seq:
                raise EdgeStreamError(
                    f"nonconsecutive EDGE seq {edge.seq}, expected "
                    f"{expected_seq}"
                )
            expected_seq += 1
            if last_time is not None and edge.time_us < last_time:
                raise EdgeStreamError(
                    f"nonmonotone EDGE time {edge.time_us} after {last_time}"
                )
            last_time = edge.time_us
            if edge.signal == "STEP":
                if edge.level == 1:
                    if step_level != 0:
                        raise EdgeStreamError(
                            "STEP high without preceding low (missing step)"
                        )
                    if edge.direction not in (1, -1):
                        raise EdgeStreamError(
                            f"STEP rising edge with direction "
                            f"{edge.direction}"
                        )
                    step_level = 1
                    rising.append((edge.time_us, edge.direction))
                elif edge.level == 0:
                    if step_level != 1:
                        raise EdgeStreamError(
                            "STEP low without preceding high"
                        )
                    if edge.direction != 0:
                        raise EdgeStreamError(
                            f"STEP falling edge with direction "
                            f"{edge.direction}"
                        )
                    step_level = 0
                else:
                    raise EdgeStreamError(f"bad STEP level {edge.level}")
            elif edge.signal == "DIR":
                if edge.level not in (0, 1) or edge.direction != 0:
                    raise EdgeStreamError(
                        f"bad DIR edge level={edge.level} "
                        f"direction={edge.direction}"
                    )
            else:
                raise EdgeStreamError(f"unknown signal {edge.signal!r}")
        if seq_next != expected_seq:
            raise EdgeStreamError(
                f"EDGES seq_next {seq_next} does not match next expected "
                f"sequence {expected_seq}"
            )
        self.edges_expected_seq = expected_seq
        self.last_edge_time = last_time
        self.step_level = step_level
        self.now_us = max(self.now_us, now_us)
        self.dumps += 1
        return EdgeDump(
            edges=new_edges,
            rising=tuple(rising),
            now_us=now_us,
            seq_next=seq_next,
            pos=pos,
            steps=steps,
            step_level=step_level,
            dirinv=dirinv,
        )

    # -- LIMIT -------------------------------------------------------------
    def limit(self, asserted: int) -> None:
        if asserted not in (0, 1):
            raise SupervisorError(f"bad LIMIT level {asserted!r}")
        reply = self.link.request(f"LIMIT {asserted}")
        if not isinstance(reply, OkReply):
            raise SupervisorError(f"LIMIT {asserted} failed: {reply!r}")
        if reply.payload != f"LIMIT {asserted}":
            raise SupervisorError(f"bad LIMIT reply: {reply.raw!r}")
        self.limit_asserted = bool(asserted)

    def get_limit(self) -> int:
        reply = self.link.request("GET LIMIT")
        if not isinstance(reply, OkReply):
            raise SupervisorError(f"GET LIMIT failed: {reply!r}")
        m = LIMIT_RE.fullmatch(reply.payload)
        if m is None:
            raise SupervisorError(f"bad GET LIMIT reply: {reply.raw!r}")
        return int(m.group(1))

    # -- status / moves ----------------------------------------------------
    def status(self) -> StatusReply:
        reply = self.link.request("STATUS")
        if not isinstance(reply, StatusReply):
            raise SupervisorError(f"STATUS reply expected, got {reply!r}")
        return reply

    def wait_idle(self, chunk_cap_us: int = SCAN_ADVANCE_CHUNK_US,
                  max_chunks: int = 1000) -> StatusReply:
        """Advance bounded chunks until the core is IDLE or FAULT."""
        for _ in range(max_chunks):
            status = self.status()
            if status.state in ("IDLE", "FAULT"):
                return status
            self.advance(chunk_cap_us)
        raise SupervisorError("wait_idle exceeded the chunk limit")

    # -- homing ------------------------------------------------------------
    def _initial_switch_state(self, scenario: HomingScenario) -> int:
        if scenario.initial_machine_mm <= scenario.switch_mm:
            return 1
        return 0

    def _switch_unreachable(self, scenario: HomingScenario) -> bool:
        if scenario.initial_machine_mm <= scenario.switch_mm:
            return False
        if scenario.homedir < 0:
            distance = (scenario.initial_machine_mm - scenario.switch_mm) / scenario.step_mm
        else:
            distance = (scenario.switch_mm - scenario.initial_machine_mm) / scenario.step_mm
        if distance < 0:
            return True
        return distance > scenario.homelimit_steps

    def home(self, scenario: Optional[HomingScenario] = None,
             chunk_cap_us: int = CHECKPOINT_US,
             checkpoint_us: int = CHECKPOINT_US,
             max_virtual_us: int = 130_000_000) -> HomingResult:
        """Run HOME with the simulated limit switch driven from the edge stream."""
        if scenario is None:
            scenario = DEFAULT_SCENARIO
        if (isinstance(checkpoint_us, bool)
                or not isinstance(checkpoint_us, int)
                or not (1 <= checkpoint_us <= CHECKPOINT_US)):
            raise SupervisorError(
                f"checkpoint_us must be an integer in 1..{CHECKPOINT_US}: "
                f"{checkpoint_us!r}"
            )
        if (isinstance(chunk_cap_us, bool)
                or not isinstance(chunk_cap_us, int)
                or not (1 <= chunk_cap_us <= CHECKPOINT_US)):
            raise SupervisorError(
                f"chunk_cap_us must be an integer in 1..{CHECKPOINT_US}: "
                f"{chunk_cap_us!r}"
            )
        start_now = self.advance_once(0)
        self.limit(self._initial_switch_state(scenario))
        reply = self.link.request("HOME")
        if not isinstance(reply, OkReply) or reply.payload != "HOMING":
            status = None
            try:
                status = self.status()
            except Exception:
                pass
            error = f"HOME rejected: {reply.raw if hasattr(reply, 'raw') else reply!r}"
            return HomingResult(
                False, status, 0, 0, scenario.initial_machine_mm,
                0, 0, self.edges_expected_seq, error,
            )
        start_us = start_now
        machine_pos = Fraction(scenario.initial_machine_mm)
        approach_steps = 0
        backoff_steps = 0
        edge_count = 0
        status = None
        unreachable = self._switch_unreachable(scenario)

        if unreachable:
            # The switch cannot be reached before HOMELIMIT; no switch change
            # can occur, so bounded 1 s chunks are safe.
            while True:
                status = self.status()
                if status.state in ("IDLE", "FAULT"):
                    break
                if self.now_us - start_us > max_virtual_us:
                    raise SupervisorError("HOME exceeded the virtual-time bound")
                self.advance(min(SCAN_ADVANCE_CHUNK_US, max_virtual_us))
            dump = self.edges_dump()
            for _t, direction in dump.rising:
                machine_pos += scenario.step_mm * direction
                if direction == scenario.homedir:
                    approach_steps += 1
                else:
                    backoff_steps += 1
            edge_count = len(dump.edges)
            result = self._finish_home(
                status, scenario, machine_pos, approach_steps,
                backoff_steps, self.now_us - start_us, edge_count,
            )
            return result

        next_checkpoint = start_us + checkpoint_us
        while True:
            status = self.status()
            if status.state in ("IDLE", "FAULT"):
                break
            if self.now_us - start_us > max_virtual_us:
                raise SupervisorError("HOME exceeded the virtual-time bound")
            delta = next_checkpoint - self.now_us
            if delta > 0:
                self.advance(delta, chunk_cap_us=chunk_cap_us)
            dump = self.edges_dump()
            edge_count += len(dump.edges)
            for _t, direction in dump.rising:
                machine_pos += scenario.step_mm * direction
                if direction == scenario.homedir:
                    approach_steps += 1
                else:
                    backoff_steps += 1
            if (not self.limit_asserted
                    and machine_pos <= scenario.switch_mm):
                self.limit(1)
            elif (self.limit_asserted
                  and machine_pos >= scenario.release_mm):
                self.limit(0)
            next_checkpoint += checkpoint_us
        status = self.status()
        result = self._finish_home(
            status, scenario, machine_pos, approach_steps, backoff_steps,
            self.now_us - start_us, edge_count,
        )
        return result

    def _finish_home(self, status, scenario, machine_pos, approach_steps,
                     backoff_steps, elapsed_us, edge_count) -> HomingResult:
        ok = (
            isinstance(status, StatusReply)
            and status.state == "IDLE"
            and status.valid_position
            and status.pos == 0
            and (status.faults & FAULT_HOMING_FAILED) == 0
            and (status.faults & BLOCKING_FAULTS) == 0
        )
        error = None
        if not ok:
            if isinstance(status, StatusReply):
                if status.faults & FAULT_HOMING_FAILED:
                    error = "HOME failed with HOMING_FAILED"
                elif status.state == "FAULT":
                    error = f"HOME failed: state FAULT faults=0x{status.faults:02x}"
                else:
                    error = (
                        "HOME did not finish in IDLE with pos=0: "
                        f"state={status.state} pos={status.pos_text}"
                    )
            else:
                error = "HOME failed: no STATUS"
        return HomingResult(
            ok=ok,
            status=status,
            approach_steps=approach_steps,
            backoff_steps=backoff_steps,
            final_machine_mm=machine_pos,
            elapsed_us=elapsed_us,
            edge_count=edge_count,
            seq_next=self.edges_expected_seq,
            error=error,
        )
