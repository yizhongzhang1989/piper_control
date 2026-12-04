"""Explicit experimental ROS handoff; no CAN writer and no implicit enable.

The tracking adapter serializes this object with normal MIT publication. A timed
out mode future is retained: another request cannot race an unresolved service.
"""
import math
import time

from .motor_feedback import _six


class FirmwareJointTransport:
    def __init__(self, raw):
        self.raw = raw
        self.pending = None
        self.pending_mode = None
        self.prepared_target = None

    def native_snapshot(self, *, stop_only=False):
        state = self.raw.firmware_snapshot()
        extra = state.get('extra', {})
        age = extra.get('driver_age')
        if not isinstance(age, (int, float)) or not math.isfinite(age) or not 0 <= age < .2:
            raise RuntimeError('Fresh driver feedback required for firmware handoff')
        driver = extra['driver']
        confirmation = driver.get('can_tx_confirmation', {})
        if (not stop_only and (confirmation.get('supported') is not True or confirmation.get('failed') is not False
                or driver.get('position_hold_on_timeout') is not True
                or type(driver.get('mit_target_revision')) is not int)):
            raise RuntimeError('Driver lacks confirmed experimental handoff capabilities')
        return state, driver

    def snapshot(self, *, recovery=False):
        state, driver = self.native_snapshot()
        extra = state['extra']
        errors = list(state.get('errors', []))
        if recovery:
            errors = [error for error in errors if error != extra.get('driver_last_error')]
        age = state.get('feedback_age')
        if (not state.get('connected') or not state.get('enabled') or errors
                or not isinstance(age, (int, float)) or not math.isfinite(age) or not 0 <= age < .2):
            raise RuntimeError('Fresh enabled robot and driver feedback required for firmware handoff')
        q, dq = _six(state['positions']), _six(state['velocities'])
        if any(abs(x) < .006 for x in q):
            raise RuntimeError('Firmware joint experiment cannot use zero-band output feedback')
        firmware = extra.get('firmware') or {}
        if (firmware.get('ctrl_mode') != 1 or firmware.get('teach_status') == 1
                or firmware.get('err_code', 0) != 0 or firmware.get('arm_status', 0) != 0):
            raise RuntimeError('Firmware is under another control mode')
        return state, driver, firmware, q, dq

    def stationary(self, *, recovery=False):
        snapshot = self.snapshot(recovery=recovery)
        if max(map(abs, snapshot[4])) > .01:
            raise RuntimeError('Firmware handoff requires stationary measured joints')
        return snapshot

    def clear_completed_request(self):
        if self.pending is not None:
            if not self.pending.done():
                raise RuntimeError('Previous firmware mode request is unresolved; normal publication remains blocked')
            # Its state may have changed even if the request failed. The caller
            # must inspect fresh telemetry; this is never an automatic retry.
            self.pending = None
            self.pending_mode = None

    def _wait(self, predicate, *, timeout=.3, keepalive=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            value = predicate()
            if value:
                return value
            if keepalive is not None:
                keepalive()
            time.sleep(.005)
        raise TimeoutError('Firmware handoff acknowledgement timed out; explicit recovery required')

    def _mode(self, mode):
        self.clear_completed_request()
        self.pending_mode = mode
        self.pending = self.raw.firmware_request_mode(mode)
        self._wait(self.pending.done)
        response = self.pending.result()
        self.pending = None
        self.pending_mode = None
        if not response.success:
            raise RuntimeError(response.message)

    def prepare_mit(self, motor_target):
        target = list(_six(motor_target))
        _, before, _, _, _ = self.stationary(recovery=True)
        revision = before['mit_target_revision']
        self.prepared_target = target
        publish = lambda: self.raw.command(target, [0.]*6, torque=[0.]*6)
        publish()
        def accepted():
            _, driver, _, _, _ = self.snapshot(recovery=True)
            return (driver['mit_target_revision'] > revision
                    and driver.get('mit_target') == target
                    and driver.get('mit_target_velocity') == [0.]*6
                    and driver.get('mit_target_torque') == [0.]*6)
        self._wait(accepted, keepalive=publish)
        return target

    def enter(self, motor_hold):
        self.clear_completed_request()
        _, driver, firmware, _, _ = self.stationary()
        if driver['mode'] != 'mit' or firmware.get('mode_feedback') != 6 or not driver.get('mit_ready'):
            raise RuntimeError('Entry requires a confirmed MIT hold')
        self.prepare_mit(motor_hold)
        self._mode('joint_stream')
        def entered():
            _, state, fw, _, _ = self.snapshot()
            if (state['mode'] == 'joint_stream' and fw.get('mode_feedback') == 1
                    and state.get('joint_stream_ready') and not state.get('joint_stream_latched')):
                return list(_six(state['joint_stream_target']))
        return self._wait(entered)

    def hold(self):
        self.clear_completed_request()
        _, driver = self.native_snapshot(stop_only=True)
        if driver['mode'] != 'joint_stream':
            raise RuntimeError('No confirmed native joint stream to latch; explicit MIT recovery required')
        self._mode('joint_stream_hold')
        def held():
            _, native = self.native_snapshot(stop_only=True)
            if native['mode'] == 'joint_stream' and native.get('joint_stream_latched') is True:
                # A previously published target may arrive before the hold
                # service. Adopt the native held TARGET, never measured drift.
                return list(_six(native['joint_stream_target']))
        return self._wait(held)

    def restore(self, motor_position):
        self.clear_completed_request()
        _, driver, firmware, _, _ = self.stationary(recovery=True)
        if driver['mode'] == 'mit':
            # A previously timed-out return may already have completed. Asking
            # SetMode('mit') again would RELEASE the native MIT target.
            if (firmware.get('mode_feedback') != 6 or not driver.get('mit_ready')
                    or driver.get('mit_target_velocity') != [0.]*6
                    or driver.get('mit_target_torque') != [0.]*6
                    or driver.get('mit_target') != self.prepared_target
                    or any(k <= 0 for k in _six(driver.get('applied_kp', [])))):
                raise RuntimeError('Existing MIT target is not a confirmed stationary hold')
            return list(_six(driver['mit_target']))
        if driver['mode'] != 'joint_stream' or not driver.get('joint_stream_latched'):
            raise RuntimeError('Explicitly hold the joint stream before returning to MIT')
        target = self.prepare_mit(motor_position)
        self._mode('mit')
        def restored():
            state, native, fw, _, _ = self.snapshot()
            return (native['mode'] == 'mit' and native.get('mit_ready')
                    and fw.get('mode_feedback') == 6 and state.get('command_ready')
                    and native.get('mit_target') == target)
        self._wait(restored, keepalive=lambda: self.raw.command(target, [0.]*6, torque=[0.]*6))
        return target

    def send(self, target, speed_percent=1):
        _, driver, firmware, q, _ = self.snapshot()
        values = list(_six(target))
        if (driver['mode'] != 'joint_stream' or firmware.get('mode_feedback') != 1
                or not driver.get('joint_stream_ready') or driver.get('joint_stream_latched')):
            raise RuntimeError('Joint stream is not ready; explicit recovery required')
        if type(speed_percent) is not int or not 1 <= speed_percent <= 5:
            raise ValueError('Firmware speed_percent must be an integer in 1..5')
        if any(abs(v) < .006 or abs(v-measured) > .005 for v, measured in zip(values, q)):
            raise ValueError('Firmware target exceeds the 0.005 rad measured lead or zero-band bound')
        lower, upper = _six(driver['joint_lower']), _six(driver['joint_upper'])
        if any(not low <= v <= high for v, low, high in zip(values, lower, upper)):
            raise ValueError('Firmware target exceeds native joint limits')
        self.raw.firmware_send_joints(values, speed_percent)
