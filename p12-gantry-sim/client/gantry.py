"""High-level gantry client: guard logic only (SPEC Section 4.2, Stage 3a).

Guards implemented here:

- `move()` before a successful `HOME` raises `NotHomedError` before any byte is
  sent to either host.
- The bench override requires a successful `FORCEVALID` (`OK FORCEVALID 0`)
  before `move()` is allowed without a home.  The override sets a separate
  `bench_valid` flag, never `homed`, and logs that the position is assumed.
  There is no constructor flag that bypasses the interlock.
- Starting a `HOME` immediately clears the homed flag for that axis.
- `STOP` or a failed `HOME` leaves the homed flag false; an `ERR POSITION`
  reply while the cached flag is true also clears it.
"""

import logging

from .axis_link import AxisLink
from .protocol import ErrReply, OkReply, StatusReply

FAULT_HOMING_FAILED = 0x08
AXES = ("x", "y")

# Host-only simulation timings for a successful HOME with the p01 defaults
# (HOMEDIR=-1, HOMESPEED=1000 steps/s, ACCEL=400 steps/s^2, HOMEBACKOFF=50).
# The simulated switch is asserted after the approach time and released
# during the back-off.
HOME_APPROACH_US = 600000
HOME_RELEASE_US = 100000
RUNIDLE_LIMIT = "RUNIDLE 120000000"


class GantryError(Exception):
    """Base class for gantry client errors."""


class NotHomedError(GantryError):
    """MOVE refused by the client interlock; nothing was sent."""


class Gantry:
    """Two axis links plus the homing and bench-override interlock."""

    def __init__(self, links=None, exe=None, timeout: float = 5.0) -> None:
        if links is None:
            links = {
                axis: AxisLink(exe=exe, timeout=timeout) for axis in AXES
            }
        self.links = dict(links)
        self._homed = {axis: False for axis in AXES}
        self._bench_valid = {axis: False for axis in AXES}
        self.bench_log = []
        self.logger = logging.getLogger("p12.gantry")

    # -- lifecycle ---------------------------------------------------------
    def close(self) -> None:
        for link in self.links.values():
            link.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    # -- helpers -----------------------------------------------------------
    def _check_axis(self, axis: str) -> str:
        if axis not in AXES:
            raise ValueError(f"unknown axis {axis!r}; expected one of {AXES}")
        return axis

    def _axis_list(self, axis):
        return list(AXES) if axis is None else [self._check_axis(axis)]

    def is_homed(self, axis: str) -> bool:
        return self._homed[self._check_axis(axis)]

    def is_bench_valid(self, axis: str) -> bool:
        return self._bench_valid[self._check_axis(axis)]

    # -- operations --------------------------------------------------------
    def status(self, axis: str) -> StatusReply:
        self._check_axis(axis)
        reply = self.links[axis].request("STATUS")
        if not isinstance(reply, StatusReply):
            raise GantryError(f"STATUS reply expected, got {reply!r}")
        return reply

    def home(self, axis=None, simulate_switch: bool = True):
        """Home one or both axes; the homed flag is cleared before sending."""
        axes = self._axis_list(axis)
        for name in axes:
            self._homed[name] = False
        results = {}
        for name in axes:
            link = self.links[name]
            reply = link.request("HOME")
            if not (isinstance(reply, OkReply) and reply.payload == "HOMING"):
                results[name] = reply
                continue
            if simulate_switch:
                link.request(f"ADVANCE {HOME_APPROACH_US}")
                link.request("LIMIT 1")
                link.request(f"ADVANCE {HOME_RELEASE_US}")
                link.request("LIMIT 0")
            link.request(RUNIDLE_LIMIT)
            status = self.status(name)
            ok = (
                isinstance(status, StatusReply)
                and status.state == "IDLE"
                and status.valid_position
                and status.pos == 0
                and (status.faults & FAULT_HOMING_FAILED) == 0
            )
            if ok:
                self._homed[name] = True
            results[name] = status
        return results if axis is None else results[axis]

    def force_valid(self, axis: str):
        """Bench override: only `OK FORCEVALID 0` sets bench_valid."""
        self._check_axis(axis)
        reply = self.links[axis].request("FORCEVALID")
        if isinstance(reply, OkReply) and reply.payload == "FORCEVALID 0":
            self._bench_valid[axis] = True
            message = (
                f"axis {axis}: position assumed 0, not homed (bench override)"
            )
            self.bench_log.append((axis, "position assumed 0, not homed"))
            self.logger.warning(message)
        return reply

    def move(self, axis: str, signed_steps: int, wait: bool = True):
        """Send MOVE after the interlock; a rejected MOVE is returned as-is."""
        self._check_axis(axis)
        if isinstance(signed_steps, bool) or not isinstance(signed_steps, int):
            raise ValueError("signed_steps must be an integer")
        if not (self._homed[axis] or self._bench_valid[axis]):
            raise NotHomedError(
                f"MOVE on axis {axis} refused: not homed and no bench override; "
                "nothing was sent"
            )
        link = self.links[axis]
        reply = link.request(f"MOVE {signed_steps}")
        if isinstance(reply, ErrReply):
            if reply.code == "POSITION" and self._homed[axis]:
                self._homed[axis] = False
            return reply
        if not wait:
            return reply
        link.request(RUNIDLE_LIMIT)
        return self.status(axis)

    def stop(self, axis=None):
        """Send STOP; the homed flag for the axis is left false."""
        axes = self._axis_list(axis)
        replies = {}
        for name in axes:
            self._homed[name] = False
            replies[name] = self.links[name].request("STOP")
        return replies if axis is None else replies[axis]
