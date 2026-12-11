"""Independent, sticky X1 write interlock for Modbus and SDK hand nodes.

Reads remain available. No device write (including pause, clear-error and exit
open) is admitted before fresh X1=1 or after the interlock has latched.
"""

import json
import re
import threading
import time


def now_us():
    return time.monotonic_ns() // 1000


class PhotoelectricInterlock:
    def __init__(self, config=None, *, endpoint="", clock_id=""):
        config = config or {}
        self.enabled = config.get("enabled", False)
        self.publisher = config.get("publisher_id", "aviator_photoelectric")
        self.channel = config.get("channel", "X1")
        timeout = config.get("timeout_ms", 500)
        if (
            type(self.enabled) is not bool
            or not isinstance(self.publisher, str)
            or not self.publisher
            or self.channel != "X1"
            or type(timeout) is not int
            or not 50 <= timeout <= 5000
        ):
            raise ValueError("Invalid photoelectric_emergency hand interlock configuration")
        self.timeout_us = timeout * 1000
        self.endpoint, self.clock_id = endpoint, clock_id
        self.armed = self.latched = False
        self.reason = ""
        self.sample = self.received = self.sequence = 0
        self.invalid_since = None
        self.session = ""
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = None

    def _latch(self, reason):
        if not self.latched:
            self.reason = reason
        self.latched = True

    def _expire(self, now):
        # Preserve the full invalid grace period without refreshing the real sample.
        if self.armed and self.invalid_since is not None:
            if not 0 <= now - self.invalid_since < self.timeout_us:
                self._latch("Photoelectric X1 invalid for timeout interval")
        elif self.armed and (
            not 0 <= now - self.sample < self.timeout_us
            or not 0 <= now - self.received < self.timeout_us
        ):
            self._latch("Photoelectric X1 sample expired")

    def status(self, now=None):
        with self.lock:
            if self.enabled:
                self._expire(now_us() if now is None else now)
            return dict(
                enabled=self.enabled,
                latched=self.latched,
                reason=self.reason,
                write_allowed=not self.enabled or (self.armed and not self.latched),
            )

    def receive(self, message, now=None):
        now = now_us() if now is None else now
        if not self.enabled or not isinstance(message, dict):
            return
        if (
            message.get("msg_type") != "PhotoelectricState"
            or not isinstance(message.get("version"), str)
            or not re.fullmatch(r"1\.\d+", message["version"])
            or message.get("publisher_id") != self.publisher
            or message.get("clock_id") != self.clock_id
            or message.get("channel") != self.channel
        ):
            return
        session, seq, sample = (
            message.get(k) for k in ("session_id", "sequence", "sample_mono_us")
        )
        valid = message.get("valid")
        if (
            not isinstance(session, str)
            or not session
            or type(valid) is not bool
            or type(seq) is not int
            or not 0 < seq < 2**53
            or type(sample) is not int
            or not 0 <= sample < 2**53
        ):
            return
        with self.lock:
            # Expire before processing new evidence; a late 1 cannot rearm us.
            self._expire(now)
            if self.latched:
                return
            if (
                (session == self.session and seq <= self.sequence)
                or sample > now
                or (valid and sample < self.sample)
                or (session != self.session and self.sequence and valid and sample <= self.sample)
            ):
                return
            self.session, self.sequence = session, seq
            if not valid:
                if self.armed and self.invalid_since is None:
                    self.invalid_since = now
                return
            value = message.get("value")
            if (
                type(value) is not int
                or value not in (0, 1)
                or not sample
                or now - sample >= self.timeout_us
            ):
                if self.armed:
                    self._latch("Photoelectric X1 invalid or stale")
                return
            self.sample, self.received = sample, now
            self.invalid_since = None
            if value == 0:
                self._latch("Photoelectric X1=0")
            else:
                self.armed = True

    def start(self):
        if self.enabled and self.thread is None:
            self.thread = threading.Thread(target=self._run, name="hand-photoelectric", daemon=True)
            self.thread.start()

    def _run(self):
        try:
            import zmq

            with zmq.Context() as context:
                with context.socket(zmq.SUB) as sub:
                    sub.setsockopt(zmq.LINGER, 0)
                    sub.setsockopt(zmq.RCVHWM, 256)
                    sub.setsockopt(zmq.SUBSCRIBE, b"photoelectric.state")
                    sub.connect(self.endpoint)
                    while not self.stop.is_set():
                        self.status()
                        if not sub.poll(2):
                            continue
                        frames = sub.recv_multipart()
                        if (
                            len(frames) != 2
                            or frames[0] != b"photoelectric.state"
                            or len(frames[1]) > 65536
                        ):
                            continue
                        try:
                            self.receive(json.loads(frames[1], object_pairs_hook=_unique_object))
                        except (ValueError, UnicodeError):
                            continue
        except Exception as exc:
            with self.lock:
                self._latch(f"Photoelectric receiver failed: {exc}")

    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join()


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("Duplicate JSON key")
        result[key] = value
    return result
