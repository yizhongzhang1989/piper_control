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
        self._reset_statistics()

    def _reset_statistics(self):
        self.speed_squared = [0.] * 6
        self.current_mean = [0.] * 6
        self.current_m2 = [0.] * 6
        self.motor_min = [None] * 6
        self.motor_max = [None] * 6
        self.motor_first = [None] * 6
        self.output_counts = [0] * 6
        self.output_min = [None] * 6
        self.output_max = [None] * 6
        self.output_first = [None] * 6
        self.output_last = [None] * 6
        self.statistics_error = None

    def observe_output(self, index, position, stamp, now):
        """Unfiltered output encoder samples, separate from motor feedback."""
        if self.limit is None or stamp <= self.armed_at:
            return
        previous = self.output_last[index]
        if previous is not None and stamp <= previous:
            return
        if (not math.isfinite(now) or not 0 <= now-stamp <= self.timeout
                or stamp-(self.armed_at if previous is None else previous) > self.timeout):
            self.statistics_error = self.statistics_error or 'Output encoder timestamp or gap invalid'
        if previous is None:
            self.output_first[index] = stamp
            self.output_min[index] = self.output_max[index] = position
        else:
            self.output_min[index] = min(self.output_min[index], position)
            self.output_max[index] = max(self.output_max[index], position)
        self.output_last[index] = stamp
        self.output_counts[index] += 1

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
        self._reset_statistics()

    def _trip(self, reason, now, index=None, stamp=None, velocity=None):
        if self.event is None:
            self.event = dict(reason=reason, generation=self.generation,
                              detected_monotonic=now, motor_index=index,
                              received_monotonic=stamp, velocity_rad_s=velocity,
                              limit_rad_s=self.limit)

    def observe(self, index, velocity, stamp, now, position=None, current=None):
        """Called only for complete, accepted, monotonically ordered motor frames."""
        if self.limit is None or stamp <= self.armed_at or stamp <= self.stamps[index]:
            return
        previous = max(self.stamps[index], self.armed_at)
        self.stamps[index] = stamp
        self.counts[index] += 1
        self.peaks[index] = max(self.peaks[index], abs(velocity))
        self.speed_squared[index] += velocity * velocity
        if position is None or current is None:
            self.statistics_error = self.statistics_error or 'Motor position/current statistics unavailable'
        else:
            if self.motor_first[index] is None:
                self.motor_first[index] = stamp
                self.motor_min[index] = self.motor_max[index] = position
            else:
                self.motor_min[index] = min(self.motor_min[index], position)
                self.motor_max[index] = max(self.motor_max[index], position)
            delta = current-self.current_mean[index]
            self.current_mean[index] += delta/self.counts[index]
            self.current_m2[index] += delta*(current-self.current_mean[index])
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
                    sampled_monotonic=now,
                    ready=self.limit is not None and all(self.counts) and self.event is None,
                    generation=self.generation, armed_monotonic=self.armed_at,
                    feedback_timeout_s=self.timeout, received_counts=list(self.counts),
                    peak_abs_velocity_rad_s=list(self.peaks), event=copy.deepcopy(self.event),
                    statistics=dict(version=1, error=self.statistics_error,
                        speed_rms_rad_s=[math.sqrt(s/n) if n else None for s,n in zip(self.speed_squared,self.counts)],
                        current_ac_rms_a=[math.sqrt(max(0.,s/n)) if n else None for s,n in zip(self.current_m2,self.counts)],
                        motor_min_rad=list(self.motor_min), motor_max_rad=list(self.motor_max),
                        motor_first_monotonic=list(self.motor_first), motor_last_monotonic=list(self.stamps),
                        output_counts=list(self.output_counts), output_min_rad=list(self.output_min),
                        output_max_rad=list(self.output_max), output_first_monotonic=list(self.output_first),
                        output_last_monotonic=list(self.output_last)),
                    scope='Received motor frames; software stop, not a hard velocity limit')
