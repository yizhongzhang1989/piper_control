"""Latch violations from every received motor frame, without sending commands.

The caller serializes access with its encoder lock. This is a sampled software
monitor, not a hard speed limiter or a safety-rated stop.
"""
import copy
import math


class VelocityGuard:
    timeout = .03

    def __init__(self):
        self.limit = None
        self.generation = 0
        self.armed_at = None
        self.stamps = [None] * 6
        self.counts = [0] * 6
        self.peaks = [0.] * 6
        self.event = None

    def configure(self, limit, now, stamps, velocities):
        if limit is None:
            self.limit = None  # Keep the last event as diagnostic evidence.
            return
        if self.limit is not None:
            raise RuntimeError('Clear the velocity guard before changing or rearming it')
        if (type(limit) not in (int, float) or not math.isfinite(limit) or not .005 <= limit <= 3.
                or not math.isfinite(now) or len(stamps) != 6 or len(velocities) != 6):
            raise ValueError('Velocity guard requires a finite limit in 0.005..3 rad/s')
        if (any(t is None or not math.isfinite(t) or not 0 <= now-t <= self.timeout for t in stamps)
                or any(v is None or not math.isfinite(v) or abs(v) > limit for v in velocities)):
            raise RuntimeError('Fresh motor feedback within the requested velocity limit is required')
        self.limit = float(limit)
        self.generation += 1
        self.armed_at = now
        self.stamps = list(stamps)
        self.counts = [0] * 6
        self.peaks = [abs(v) for v in velocities]
        self.event = None

    def _trip(self, reason, now, index=None, stamp=None, velocity=None):
        if self.event is None:
            self.event = dict(reason=reason, generation=self.generation,
                              detected_monotonic=now, motor_index=index,
                              received_monotonic=stamp, velocity_rad_s=velocity,
                              limit_rad_s=self.limit)

    def observe(self, index, velocity, stamp, now):
        """Called only for complete, accepted, monotonically ordered motor frames."""
        if self.limit is None or stamp <= self.armed_at or stamp <= self.stamps[index]:
            return
        previous = max(self.stamps[index], self.armed_at)
        self.stamps[index] = stamp
        self.counts[index] += 1
        self.peaks[index] = max(self.peaks[index], abs(velocity))
        if not math.isfinite(now) or not 0 <= now-stamp <= self.timeout:
            self._trip('motor frame timestamp is stale or in the future', now, index, stamp, velocity)
        elif stamp-previous > self.timeout:
            self._trip('motor feedback gap exceeds 30 ms', now, index, stamp, velocity)
        elif abs(velocity) > self.limit:
            self._trip('motor velocity exceeds configured limit', now, index, stamp, velocity)

    def snapshot(self, now, receiver_error=None):
        if self.limit is not None:
            if receiver_error:
                self._trip('motor feedback receiver failed: '+str(receiver_error), now)
            for index, stamp in enumerate(self.stamps):
                if not math.isfinite(now) or not 0 <= now-stamp <= self.timeout:
                    self._trip('motor feedback age exceeds 30 ms or is in the future', now, index, stamp)
        return dict(available=True, armed=self.limit is not None, limit_rad_s=self.limit,
                    ready=self.limit is not None and all(self.counts) and self.event is None,
                    generation=self.generation, armed_monotonic=self.armed_at,
                    feedback_timeout_s=self.timeout, received_counts=list(self.counts),
                    peak_abs_velocity_rad_s=list(self.peaks), event=copy.deepcopy(self.event),
                    scope='Received motor frames; software stop, not a hard velocity limit')
