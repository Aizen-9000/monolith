"""Optional keepalive timer for an axis link (SPEC Section 4.2).

A background thread sends `KEEPALIVE` at the chosen wall-clock interval.  It
sends through `link.request("KEEPALIVE")`, which takes the link's
request/response lock and request queue, so a keepalive can never overtake or
interleave with another command and its reply.  A keepalive that falls due
during an outstanding request waits behind it and is sent as soon as the link
is free.
"""

import threading


class KeepAlive:
    """Send KEEPALIVE on a timer without interleaving with commands."""

    def __init__(self, link, interval: float) -> None:
        if interval <= 0:
            raise ValueError("interval must be positive")
        self.link = link
        self.interval = float(interval)
        self.sent = 0
        self.last_reply = None
        self.errors = []
        self._stop = threading.Event()
        self._thread = None

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("keepalive already started")
        self._thread = threading.Thread(
            target=self._run, name="p12-keepalive", daemon=True
        )
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.wait(self.interval):
            try:
                reply = self.link.request("KEEPALIVE")
            except Exception as exc:
                self.errors.append(exc)
                return
            self.sent += 1
            self.last_reply = reply

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=3.0)
        self._thread = None
