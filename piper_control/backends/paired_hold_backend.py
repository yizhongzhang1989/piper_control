"""Tracking-side atomic paired publication and native-authoritative recovery."""
from __future__ import annotations

import copy
import json
import os

from .paired_hold_checkpoint import _validate_checkpoint, reconcile_checkpoint, identify_pair
from .retained_gain_observation import NativeGainWitness


def recover_pending_pair(backend, saved):
    """Called before tracking restoration; never sends a command or changes gains."""
    path = backend.holding_damping_path()
    try:
        preliminary = json.loads(path.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return saved  # Existing controller recovery handles other intent errors.
    if not isinstance(preliminary, dict) or preliminary.get('schema_version') not in (7,8,12):
        return saved
    try:return _recover_pending_pair(backend, saved, path)
    except Exception as exc:
        raise RuntimeError('Paired hold checkpoint recovery failed; native hold remains unchanged') from exc


def _recover_pending_pair(backend, saved, path):
    from piper_control.holding_damping import read_intent
    record = read_intent(path, dict(namespace=backend.raw.namespace,
                                   can_port=backend.raw.config['can_port']))
    if not record['requires_restore']:
        return saved
    witness = NativeGainWitness(record['paired_checkpoints']['native_identity'])
    witness.check()
    state = backend.raw.firmware_snapshot()
    d = state['extra']['driver']
    if (not state['enabled'] or not state['connected'] or not state['command_ready'] or state['errors']
            or not 0 <= state['feedback_age'] <= .05 or not 0 <= state['extra']['driver_age'] <= .05
            or d['mode'] != 'mit' or not d['mit_ready'] or not d['position_hold_on_timeout']
            or d['s_a_applied'] != 0 or d['mit_target_velocity'] != [0.]*6
            or d['mit_target_torque'] != [0.]*6 or d['mit_target'] != list(backend.raw.initial_target)
            or d['mit_target_kp'] != list(backend.raw.kp) or d['mit_target_kd'] != list(backend.raw.kd)):
        raise RuntimeError('Fresh unchanged native pair required for checkpoint reconciliation')
    restored, _ = reconcile_checkpoint(record['paired_checkpoints'], saved,
                                       d['mit_target_kp'], d['mit_target_kd'], d['mit_target'], backend._identity)
    witness.check()
    return restored


class PairedHoldBackend:
    """Internal primitives, called only by the leased durable transaction."""

    def paired_hold_checkpoint(self):
        with self._command_lock:
            self._queue_checkpoint()
            result = copy.deepcopy(self._pending)
            _validate_checkpoint(result)
            return result

    def _adopt_paired_checkpoint(self, row, *, durable, damping=False):
        saved = row['checkpoint']
        reference = _validate_checkpoint(saved)
        for key, value in self._identity.items():
            if saved[key] != value:
                raise RuntimeError('Paired checkpoint identity changed')
        if (saved['nominal_target'] != self._nominal or saved['offset'] != list(self.mapper.offset)
                or saved['tracking_bias'] != list(self.integral.bias)
                or (list(row['kp']) != list(self.raw.kp) if damping
                    else list(row['kd']) != list(self._hold_kd))):
            raise RuntimeError('Paired publication cannot change nominal, mapping, integral or the fixed gain')
        with self._file_lock:
            if damping:self._set_holding_damping(row['kd'])
            self.raw.kp = list(row['kp'])
            self._actuator = list(saved['actuator_target'])
            self._hold_reference = reference
            self._hold_reference_revision = saved['hold_reference_revision']
            self._hold_reference_context = copy.deepcopy(saved['hold_reference_context'])
            self._pending = copy.deepcopy(saved)
            if durable:
                self._write_paired_checkpoint(saved)

    def _write_paired_checkpoint(self, saved):
        # Caller owns the file lock; directory fsync makes acceptance durable.
        self._path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self._path.with_suffix('.tmp')
        with temporary.open('w') as stream:
            json.dump(saved, stream, allow_nan=False)
            stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary, self._path)
        fd = os.open(self._path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)

    def command_paired_hold(self, row, *, damping=False):
        with self._command_lock:
            self.frozen_hold_observation()
            guard = self.velocity_guard_status()
            if not guard['ready'] or guard['limit_rad_s'] != .02 or guard['event'] is not None:
                raise RuntimeError('Fresh 0.02 rad/s received-frame guard required for paired publication')
            # Both local values are replaced under command ownership, before
            # one MitCommand is built. The durable finite intent covers a crash
            # on either side of publication and any ambiguous publish failure.
            self._adopt_paired_checkpoint(row, durable=False, damping=damping)
            self.raw.command(self._actuator, [0.]*6, torque=[0.]*6)

    def adopt_confirmed_pair(self, record, index):
        """Explicit recovery/adoption: durable metadata only, no publication."""
        with self._command_lock:
            value = self.frozen_hold_observation()
            d = value['state']['extra']['driver']
            witness = NativeGainWitness(record['native_identity'])
            witness.check()
            if identify_pair(record, d['mit_target_kp'], d['mit_target_kd'], d['mit_target']) != index:
                raise RuntimeError('Native pair changed before explicit adoption')
            self._adopt_paired_checkpoint(record['candidates'][index], durable=True, damping=record['version']==3)

    def flush_paired_checkpoint(self):
        with self._command_lock, self._file_lock:
            self._write_paired_checkpoint(self._pending)

    def retain_native_pair_on_close(self):
        """Close an interrupted pair without retrying an ambiguous publication.

        A fresh persistent keeper already owns a known pair. No command, gain,
        checkpoint adoption or new guardian is needed; the saved finite set
        remains locked for explicit reconciliation on the next attachment.
        """
        path=self.holding_damping_path()
        try:header=json.loads(path.read_text())
        except (FileNotFoundError,json.JSONDecodeError):return False
        if not isinstance(header,dict) or header.get('schema_version') not in (7,8,12) or not header.get('requires_restore'):
            return False
        from piper_control.holding_damping import read_intent
        record=read_intent(path,dict(namespace=self.raw.namespace,can_port=self.raw.config['can_port']))
        state=self.raw.firmware_snapshot();d=state['extra']['driver']
        if (not state['connected'] or not 0 <= state['feedback_age'] <= .05
                or not 0 <= state['extra']['driver_age'] <= .05
                or d['mode']!='mit' or not d['mit_ready'] or not d['position_hold_on_timeout']
                or d['mit_target_velocity']!=[0.]*6 or d['mit_target_torque']!=[0.]*6
                or d['friction_torque']!=[0.]*6 or d['output_torque']!=[0.]*6
                or not d['can_tx_confirmation']['supported'] or d['can_tx_confirmation']['failed']):
            raise RuntimeError('Cannot close paired hold without confirmed persistent native retention')
        identify_pair(record['paired_checkpoints'],d['mit_target_kp'],d['mit_target_kd'],d['mit_target'])
        with self._command_lock:
            self._holding=True
            self.flush_paired_checkpoint()
        return True
