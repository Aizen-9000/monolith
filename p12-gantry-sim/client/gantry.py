"""High-level gantry client: guard logic only (SPEC Section 4.2, Stage 3a).

Guards implemented here:

- `move()` before a successful `HOME` raises `NotHomedError` before any byte is
  sent to either host.
- The bench override requires a successful `FORCEVALID` (`OK FORCEVALID 0`)
  before `move()` is allowed without a home.  The override sets a separate
  `bench_valid` flag, never `homed`, and logs that the position is assumed.
  There is no constructor flag that bypasses the interlock.
- `home_supervised()` runs the supervised HOME.  Starting it immediately
  clears the homed flag for that axis; only a successful result sets it.
- `STOP` or a failed `HOME` leaves the homed flag false; an `ERR POSITION`
  reply while the cached flag is true also clears it.
- The legacy `home()` helper was removed.  Tests use `home_supervised()`.
"""

import logging

from .axis_link import AxisLink
from .protocol import ErrReply, OkReply, StatusReply
from .supervisor import AxisSupervisor

FAULT_HOMING_FAILED = 0x08
AXES = ("x", "y")

RUNIDLE_LIMIT = "RUNIDLE 120000000"


class GantryError(Exception):
    """Base class for gantry client errors."""


class NotHomedError(GantryError):
    """MOVE refused by the client interlock; nothing was sent."""


class Gantry:
    """Two axis links plus the homing and bench-override interlock."""

    def __init__(self, links=None, exe=None, timeout: float = 5.0,
                 trailing_wait=None) -> None:
        if links is None:
            links = {
                axis: AxisLink(exe=exe, timeout=timeout,
                               trailing_wait=trailing_wait)
                for axis in AXES
            }
        self.links = dict(links)
        self._homed = {axis: False for axis in AXES}
        self._bench_valid = {axis: False for axis in AXES}
        self._supervisors = {}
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

    def supervisor(self, axis: str) -> AxisSupervisor:
        self._check_axis(axis)
        sup = self._supervisors.get(axis)
        if sup is None:
            sup = AxisSupervisor(self.links[axis])
            self._supervisors[axis] = sup
        return sup

    def set(self, axis: str, name: str, value):
        """Send SET <name> <value> on one axis and check the exact reply."""
        self._check_axis(axis)
        key = str(name).upper()
        reply = self.links[axis].request(f"SET {key} {value}")
        if not (isinstance(reply, OkReply)
                and reply.payload == f"{key} {value}"):
            raise GantryError(f"SET {key} {value} failed: {reply!r}")
        return reply

    def get(self, axis: str, name: str):
        """Send GET <name> on one axis; return the parameter value text."""
        self._check_axis(axis)
        key = str(name).upper()
        reply = self.links[axis].request(f"GET {key}")
        prefix = f"{key} "
        if not (isinstance(reply, OkReply)
                and reply.payload.startswith(prefix)):
            raise GantryError(f"GET {key} failed: {reply!r}")
        return reply.payload[len(prefix):]

    # -- operations --------------------------------------------------------
    def status(self, axis: str) -> StatusReply:
        self._check_axis(axis)
        reply = self.links[axis].request("STATUS")
        if not isinstance(reply, StatusReply):
            raise GantryError(f"STATUS reply expected, got {reply!r}")
        return reply

    def home_supervised(self, axis, scenario=None, chunk_cap_us: int = 100,
                        checkpoint_us: int = 100):
        """Home with the virtual-time limit-switch supervisor (SPEC 3.3)."""
        axes = self._axis_list(axis)
        for name in axes:
            self._homed[name] = False
        results = {}
        for name in axes:
            result = self.supervisor(name).home(
                scenario=scenario,
                chunk_cap_us=chunk_cap_us,
                checkpoint_us=checkpoint_us,
            )
            if result.ok:
                self._homed[name] = True
            results[name] = result
        return results if axis is None else results[axis]

    def scan(self, spec=None, scenario=None, scenarios=None,
             homing_chunk_cap_us: int = 100,
             homing_checkpoint_us: int = 100):
        """Home, configure, run the scan and return the observation block."""
        from .scan import run_scan
        return run_scan(
            self, spec=spec, scenario=scenario, scenarios=scenarios,
            homing_chunk_cap_us=homing_chunk_cap_us,
            homing_checkpoint_us=homing_checkpoint_us,
        )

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
