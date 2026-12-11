"""Read-only grasp telemetry. One independent reader per hand, capped at 5 Hz.

Manual addresses are byte offsets; each returned register is already one point.
Do not apply the pendant heatmap's historical stride to these values.
"""

import threading
import time

# Grasp admission uses the palm and these three fingers only.
ZONES = (("palm", 4900, 112), ("index", 4110, 185), ("middle", 3740, 185), ("ring", 3370, 185))
POINT_THRESHOLD = 100


def summarize(data):
    result = {}
    for name, _, count in ZONES:
        values = data[name]
        if len(values) != count or any(type(v) is not int or not 0 <= v <= 4095 for v in values):
            raise ValueError(f"invalid {name} tactile frame (expected {count} values in 0..4095)")
        result[name] = dict(
            points=count,
            active_points=sum(v >= POINT_THRESHOLD for v in values),
            sum=sum(values),
            peak=max(values),
        )
    return result


class TactileReader:
    def __init__(self, links):
        self.links = links
        self.samples = {}
        self.stop_event = threading.Event()
        self.threads = []

    def start(self):
        for side, link in self.links.items():
            if link is not None:
                thread = threading.Thread(
                    target=self._loop, args=(side, link), name=f"hand-tactile-{side}", daemon=True
                )
                self.threads.append(thread)
                thread.start()

    def poll(self, side, link):
        previous = self.samples.get(side, {})
        started = time.monotonic_ns() // 1000
        try:
            link.connect()
            zones = summarize(link.read_grasp_touch())
            sample = dict(valid=True, sample_mono_us=started, zones=zones, error="")
        except Exception as exc:
            sample = dict(valid=False, sample_mono_us=started, zones={}, error=str(exc))
            # These are dedicated adapters; closing cannot affect control I/O.
            try:
                link.close()
            except Exception:
                pass
        sample.update(
            sequence=previous.get("sequence", 0) + 1,
            point_threshold=POINT_THRESHOLD,
            read_duration_ms=(time.monotonic_ns() // 1000 - started) / 1000,
        )
        self.samples[side] = sample  # Atomic replacement, including failed reads.

    def _loop(self, side, link):
        try:
            while not self.stop_event.is_set():
                due = time.monotonic() + 0.2
                self.poll(side, link)
                self.stop_event.wait(max(0, due - time.monotonic()))
        finally:
            link.close()

    def state(self, side, now):
        sample = self.samples.get(side)
        if sample is None:
            return dict(
                valid=False,
                sample_mono_us=None,
                sequence=0,
                point_threshold=POINT_THRESHOLD,
                zones={},
                error="tactile unavailable or not sampled",
            )
        sample = dict(sample)
        age = now - sample["sample_mono_us"]
        sample["age_ms"] = age / 1000
        if not 0 <= age < 500000:
            sample.update(valid=False, error="tactile feedback stale")
        return sample

    def close(self):
        self.stop_event.set()
        for thread in self.threads:
            thread.join()
