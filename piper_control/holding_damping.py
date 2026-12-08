"""Explicit recoverable stationary gain experiments with a durable command set.

The native driver remains the CAN writer. A durable intent precedes all gain
changes. Stop/lease loss freezes the last requested gains; a fresh explicit
restore is required before ordinary control resumes. Construction only reads.
"""
from __future__ import annotations

import copy
import json
import math
import os
import time
import uuid

from .backends.hold_gain_preflight import _six, equivalent_effort
from .backends.retained_gain_observation import (
    damping_candidates, stiffness_candidates, stiffness_reduction_candidates,
    identify_retained_gains, NativeGainWitness, validate_native_identity,
)


def near(a, b, tolerance=1e-8):
    return max(abs(x-y) for x,y in zip(_six(a), _six(b))) <= tolerance


def read_intent(path, identity):
    """Validate durable recovery metadata before trusting even a completed flag."""
    return validate_intent_record(json.loads(path.read_text()),identity)


def validate_intent_record(record, identity, depth=0):
    """Validate a record and the bounded ancestry of downward extensions."""
    if depth > 8:
        raise ValueError('Derating ancestry exceeds eight downward extensions')
    if (type(record['schema_version']) is not int or record['schema_version'] not in (1,2,3,4,5,6,7,8,9,10,11,12)
            or record['identity'] != identity or type(record['requires_restore']) is not bool):
        raise ValueError('Damping intent schema or identity does not match this backend')
    uuid.UUID(record['id'])
    kd, kp = _six(record['original_kd']), _six(record['kp'])
    if any(not .0001 <= v <= 100 for v in kd) or any(not 0 < v <= 500 for v in kp):
        raise ValueError('Invalid original damping intent gains')
    anchor = record['anchor']
    for key in ('nominal','actuator','offset','bias','kp'):
        _six(anchor[key])
    if (tuple(anchor['kp']) != kp or not isinstance(anchor['driver_configuration'],dict)
            or not isinstance(anchor['frames'],dict) or len(anchor['scales']) != 3
            or any(type(v) not in (int,float) or not math.isfinite(v) for v in anchor['scales'])):
        raise ValueError('Invalid damping hold anchor')
    if record['schema_version'] in (2,3,4,5,6,7,8,9,10,11,12):
        evidence=record['gain_observation']
        if evidence['kind']!='declared_native_output':raise ValueError('Unknown gain observation kind')
        validate_native_identity(evidence['native_identity'])
        if record['schema_version'] in (7,8,12):
            from .paired_holding_stiffness import validate_paired_intent
            expected=validate_paired_intent(record)
        elif record['schema_version'] in (5,6,10,11):
            from .damping_derating import validate_derating_intent
            expected=validate_derating_intent(record,depth)
        elif record['schema_version'] in (3,4):
            if record['motor_velocity_limit'] != .02 or evidence['target_kd'] != list(kd):
                raise ValueError('Stiffness intent requires fixed damping and 0.02 rad/s monitoring')
            candidates=(stiffness_reduction_candidates if record['schema_version']==4 else stiffness_candidates)
            expected=candidates(kp,kd,evidence['target_kp'],evidence['duration_s'])
        else:
            if 'target_kp' in evidence:
                raise ValueError('Varying stiffness requires intent schema 3')
            if record['schema_version']==2 and 'motor_velocity_limit' in record:
                raise ValueError('Received-frame damping monitoring requires intent schema 9')
            if record['schema_version']==9 and record.get('motor_velocity_limit') != .02:
                raise ValueError('Monitored damping intent requires 0.02 rad/s monitoring')
            expected=damping_candidates(kp,kd,evidence['target_kd'],evidence['duration_s'])
        if evidence['candidates'] != expected:
            raise ValueError('Saved damping command set is incomplete or inconsistent')
    elif 'gain_observation' in record:
        raise ValueError('Declared gain observations require intent schema 2')
    completed = record.get('completed_transition')
    if completed is not None:
        if (not isinstance(completed,dict) or completed.get('restoring') is not False
                or type(completed.get('completed_unix')) not in (int,float)
                or not math.isfinite(completed['completed_unix'])):
            raise ValueError('Invalid completed gain transition')
        pair = dict(kp=list(_six(completed['kp'])),kd=list(_six(completed['kd'])))
        if (any(not 0 < v <= 500 for v in pair['kp'])
                or any(not .0001 <= v <= 100 for v in pair['kd'])):
            raise ValueError('Invalid completed gain values')
        if 'gain_observation' in record:
            if pair != record['gain_observation']['candidates'][-1]:
                raise ValueError('Completed gains do not match the declared trial endpoint')
        elif pair['kp'] != list(kp) or max(abs(a-b) for a,b in zip(pair['kd'],kd)) > 1:
            raise ValueError('Completed damping gains exceed the original trial')
    accepted = record.get('accepted')
    if accepted is not None:
        if (not isinstance(accepted,dict) or record['requires_restore'] or completed is None
                or any(accepted.get(k)!=completed[k] for k in ('kp','kd'))
                or type(accepted.get('observation_s')) not in (int,float)
                or not 5 <= accepted['observation_s'] <= 20
                or type(accepted.get('observed_s')) not in (int,float)
                or not math.isfinite(accepted['observed_s'])
                or accepted['observed_s'] < accepted['observation_s']):
            raise ValueError('Invalid accepted gain evidence')
        validate_native_identity(accepted['native_identity'])
        monitor=accepted['monitor']
        if (monitor.get('armed') is not True or monitor.get('ready') is not True
                or monitor.get('limit_rad_s') != .02 or monitor.get('event') is not None):
            raise ValueError('Accepted gain monitoring evidence is inconsistent')
    if record['schema_version'] == 11:
        from .bounded_derating_adoption import validate_record
        validate_record(record)
    return record


class HoldingDamping:
    def __init__(self, controller):
        self.c, self.b = controller, controller.backend
        self.path = self.b.holding_damping_path()
        self.record = None
        self.active = self.locked = False
        self.accepting = False
        self.acceptance = None
        self.status, self.error = 'inactive', None
        self.pending_since = None
        self.guard_metrics = None
        self.gain_observation = self.witness = None
        self.clock = time.monotonic
        if self.path.exists():
            try:
                record = read_intent(self.path,self.identity())
                self.record = record
                self.gain_observation = record.get('gain_observation')
                self.locked = record['requires_restore'] is not False
                self.status = ('recovery_required' if self.locked else
                               'adopted_bounded_hold' if record.get('bounded_adoption') else
                               'accepted' if record.get('accepted') else 'restored')
            except Exception as exc:
                self.locked = True
                self.status, self.error = 'recovery_required', str(exc)

    def identity(self):
        return dict(namespace=self.b.raw.namespace, can_port=self.b.raw.config['can_port'])

    @property
    def varying_stiffness(self):
        return self.gain_observation is not None and 'target_kp' in self.gain_observation

    @property
    def monitored_recovery(self):
        return (self.frame_monitored or self.varying_stiffness
                or bool(self.record and self.record.get('acceptance_requested')))

    @property
    def frame_monitored(self):
        return bool(self.record and self.record['schema_version']==9)

    @property
    def derating(self):
        return False

    @property
    def monitor_limit(self):
        return .02

    @property
    def observation_velocity_limit(self):
        return .02

    def require_clear(self):
        if self.locked:
            raise RuntimeError('Holding damping experiment requires explicit restore before ordinary control')

    def snapshot(self):
        return dict(available=True, active=self.active, requires_restore=self.locked,
                    accepting=self.accepting, acceptance=copy.deepcopy(self.acceptance),
                    bounded_adoption=None if self.record is None else copy.deepcopy(self.record.get('bounded_adoption')),
                    kind='damping_derating' if self.derating else 'stiffness' if self.varying_stiffness else 'damping',
                    original_kp=None if self.record is None else self.record['kp'],
                    requested_kp=list(self.b.raw.kp), confirmed_kp=getattr(self,'confirmed_kp',None),
                    target_kp=getattr(self,'target_kp',None),
                    status=self.status, error=self.error,
                    id=None if self.record is None else self.record['id'],
                    original_kd=None if self.record is None else self.record['original_kd'],
                    requested_kd=list(self.b.raw.kd), confirmed_kd=getattr(self,'confirmed',None),
                    acknowledgement_pending=self.pending_since is not None,
                    received_frame_monitoring=self.frame_monitored or self.varying_stiffness or self.derating,
                    target_kd=getattr(self,'target',None), guard_metrics=self.guard_metrics,
                    gain_observation_source=('native_retained_fields' if self.gain_observation is None
                                             else self.gain_observation['kind']))

    def _gains(self,value):
        if 'gain_observation' in value:return value['gain_observation']
        d=value['state']['extra']['driver']
        return dict(kp=d['mit_target_kp'],kd=d['mit_target_kd'],source='native_retained_fields')

    def _check_witness(self):
        if self.witness is None:
            self.witness=NativeGainWitness(self.gain_observation['native_identity'])
        self.witness.check()

    def _identify_gains(self,value):
        return identify_retained_gains(value['state']['extra']['driver'],value['state']['positions'],
                                       self.gain_observation['candidates'])

    def _persist(self, record):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix('.tmp')
        payload = json.dumps(record, allow_nan=False)
        with temporary.open('w') as stream:
            stream.write(payload)
            stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary, self.path)
        fd = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try: os.fsync(fd)
        finally: os.close(fd)

    def _invalidate_settings(self):
        self.c._epoch += 1
        if self.c._settings is not None:
            self.c._settings.revision += 1

    def _observe(self):
        value = self.b.holding_damping_observation()
        s, d = value['state'], value['state']['extra']['driver']
        if (not s['enabled'] or not s['connected'] or not s['command_ready'] or s['errors']
                or not math.isfinite(s['feedback_age']) or not 0 <= s['feedback_age'] <= .05
                or not 0 <= s['extra']['driver_age'] <= .05
                or d['mode'] != 'mit' or not d['mit_ready'] or not d['position_hold_on_timeout']):
            raise RuntimeError('Fresh enabled persistent MIT feedback required for damping trial')
        if d.get('read_only') or d.get('cartesian_mit_active'):
            raise RuntimeError('Native retained logical gain feedback is required')
        if self.gain_observation is not None:
            self._check_witness()
            value['gain_observation']=self._identify_gains(value)
        elif 'mit_target_kp' not in d or 'mit_target_kd' not in d:
            raise RuntimeError('Native retained logical gain feedback is required')
        if (any(_six(d['mit_target_velocity'])) or any(_six(d['mit_target_torque']))
                or any(_six(d['friction_torque'])) or any(_six(d['output_torque']))
                or d['friction_scale_applied'] != 0):
            raise RuntimeError('Trial requires a zero-velocity hold without residual/friction torque')
        limit=self.observation_velocity_limit
        if max(map(abs,_six(value['motor_velocity']))) > limit or max(map(abs,_six(s['velocities']))) > limit:
            raise RuntimeError(f'Damping trial stopped: velocity exceeds {limit:g} rad/s')
        _six(s['efforts']); _six(s['positions']); _six(value['motor_positions'])
        gains = self._gains(value)
        owned_kp = near(gains['kp'],self.b.raw.kp)
        if self.varying_stiffness and self.pending_since is not None:
            owned_kp = owned_kp or (near(gains['kp'],self.confirmed_kp) and near(gains['kd'],self.confirmed))
        if (not self._owns_observed_target(value,d)
                or not near(value['nominal'],self.c._q.tolist())
                or not near(value['hold_kd'],self.b.raw.kd)
                or not owned_kp):
            raise RuntimeError('Retained target or gain ownership changed')
        confirmation = d['can_tx_confirmation']
        if not confirmation['supported'] or confirmation['failed']:
            raise RuntimeError('Native CAN output confirmation unavailable or failed')
        return value

    def _owns_observed_target(self, value, driver):
        return near(value['actuator'], driver['mit_target'])

    def _anchor(self, value):
        d = value['state']['extra']['driver']
        return dict(nominal=value['nominal'], actuator=value['actuator'],
                    offset=value['offset'], bias=value['bias'],
                    kp=(self.gain_observation['candidates'][0]['kp'] if self.varying_stiffness else list(self.b.raw.kp)),
                    driver_configuration=copy.deepcopy(d['configuration']),
                    scales=[d[k] for k in ('gravity_scale_applied','friction_scale_applied','s_a_applied')],
                    frames=copy.deepcopy(self.c.frames()))

    def _check_anchor(self, value):
        if self._anchor(value) != self.record['anchor']:
            raise RuntimeError('Damping trial target, compensation, frames or native settings changed')
        s = value['state']
        if (not near(s['positions'],self.measured_anchor,.01)
                or not near(value['motor_positions'],self.motor_anchor,.01)):
            raise RuntimeError('Damping trial displacement exceeded 0.01 rad')
        if not near(s['efforts'],self.effort_anchor,.3):
            raise RuntimeError('Damping trial measured effort change exceeded 0.3 Nm')

    def _acknowledged(self, value):
        d = value['state']['extra']['driver']
        gains=self._gains(value)
        kp = _six(d['applied_kp']); requested = _six(gains['kp'])
        if any(a <= 0 or b <= 0 for a,b in zip(kp,requested)):
            raise RuntimeError('Positive retained stiffness is required')
        adaptive = d['s_a_applied']
        if (type(adaptive) not in (int,float) or not math.isfinite(adaptive) or not 0 <= adaptive <= 5
                or any(not 1-1e-8 <= a/b <= 1+adaptive+1e-8 for a,b in zip(kp,requested))):
            raise RuntimeError('Native applied stiffness is outside its retained adaptive bounds')
        expected = [k*math.sqrt(a/b) for k,a,b in zip(self.b.raw.kd,kp,requested)]
        return (near(gains['kp'],self.b.raw.kp) and near(gains['kd'],self.b.raw.kd)
                and near(d['applied_kd'],expected,1e-6))

    def _prepare_ramp(self, value, target, duration_s, restoring, target_kp=None):
        if type(duration_s) not in (int,float) or not math.isfinite(duration_s) or not 2 <= duration_s <= 20:
            raise ValueError('Damping ramp minimum duration must be 2..20 seconds')
        target = list(_six(target)); start = list(_six(self.b.raw.kd))
        if (any(not .0001 <= v <= 100 for v in target)
                or max(abs(a-b) for a,b in zip(start,target)) > 1
                or max(abs(a-b)/duration_s for a,b in zip(start,target)) > .2):
            raise ValueError('Damping change requires positive gains, <=1 per axis and <=0.2 per second')
        if not self._acknowledged(value):
            raise RuntimeError('Native output has not confirmed the current logical damping')
        if max(abs(x) for x in value['motor_velocity']) > .005:
            raise RuntimeError('Wait for a stationary motor baseline before damping ramp')
        self.start_kd, self.target = start, target
        self.start_kp = list(_six(self.b.raw.kp))
        self.target_kp = list(_six(self.b.raw.kp if target_kp is None else target_kp))
        if max(abs(a-b)/duration_s for a,b in zip(self.start_kp,self.target_kp)) > .5:
            raise ValueError('Stiffness return rate exceeds 0.5 per second')
        self.confirmed = list(start)
        self.confirmed_kp = list(self.start_kp)
        self.measured_anchor = list(value['state']['positions'])
        self.motor_anchor = list(value['motor_positions'])
        self.effort_anchor = list(value['state']['efforts'])
        self.duration, self.restoring = duration_s, restoring
        self.started = self.last_advance = self.clock()
        self.fraction = 0.
        self.pending_since = None
        if self.gain_observation is not None:
            values=self.gain_observation['candidates']
            indexes=[i for i,v in enumerate(values) if v['kd']==start and v['kp']==self.start_kp]
            if len(indexes)!=1:raise RuntimeError('Current gain is outside the saved command set')
            self.sequence_start=self.sequence_index=indexes[0]
            self.sequence_end=0 if restoring else len(values)-1
            self.sequence_steps=abs(self.sequence_end-self.sequence_start)
            self.sequence_interval=duration_s/max(1,self.sequence_steps)
            self.fraction=0. if self.sequence_steps else 1.

    def start(self, target_kd, duration_s=4., native_identity=None, *, target_kp=None, stiffness_reduction=False):
        self.require_clear()
        if type(stiffness_reduction) is not bool or (stiffness_reduction and target_kp is None):
            raise ValueError('Stiffness reduction requires an explicit stiffness target')
        self.gain_observation=self.witness=None
        if target_kp is not None and (native_identity is None or not self.b.velocity_guard_available):
            raise RuntimeError('Stiffness trial requires a native identity and received-frame velocity monitoring')
        if native_identity is not None:
            stiffness_sequence=stiffness_reduction_candidates if stiffness_reduction else stiffness_candidates
            candidates=(damping_candidates(self.b.raw.kp,self.b.raw.kd,target_kd,duration_s) if target_kp is None else
                        stiffness_sequence(self.b.raw.kp,self.b.raw.kd,target_kp,duration_s))
            if target_kp is not None and list(target_kd) != list(self.b.raw.kd):
                raise ValueError('Stiffness trial holds damping constant')
            self.gain_observation=dict(kind='declared_native_output',native_identity=copy.deepcopy(native_identity),
                                      duration_s=duration_s,target_kd=list(target_kd),candidates=candidates)
            if target_kp is not None:self.gain_observation['target_kp']=list(target_kp)
            self._check_witness()
            proof=self.b.raw.observe_declared_gain_window(candidates,self.witness)
            if proof['index']!=0:raise RuntimeError('Initial output differs from the original declared command')
            self.c.control_lease.require()
            if self.c.control_lease.snapshot()['remaining_s']<1.5:
                raise RuntimeError('Renew the lease after static observation before starting the trial')
        value = self._observe()
        self._prepare_ramp(value,target_kd,duration_s,False,target_kp)
        record = dict(schema_version=1,id=uuid.uuid4().hex,identity=self.identity(),
                      original_kd=list(self.b.raw.kd),kp=list(self.b.raw.kp),
                      anchor=self._anchor(value),requires_restore=True,created_unix=time.time())
        if self.gain_observation is not None:
            record.update(schema_version=2,gain_observation=copy.deepcopy(self.gain_observation))
        if self.varying_stiffness:
            record.update(schema_version=4 if stiffness_reduction else 3,motor_velocity_limit=.02)
        elif self.gain_observation is not None and self.b.velocity_guard_available:
            record.update(schema_version=9,motor_velocity_limit=.02)
        # File must be durable before even a local gain replacement can occur.
        try:
            self._persist(record)
        except Exception as exc:
            # rename may have completed before a directory fsync failed.
            if self.path.exists():
                self.record,self.locked = record,True
                self.status,self.error = 'recovery_required',str(exc)
            raise
        self.record = record
        self.active = self.locked = True
        self.accepting,self.acceptance = False,None
        self.status, self.error = 'ramping', None
        if self.monitored_recovery:
            try:self.b.configure_velocity_guard(.02)
            except Exception as exc:
                self.stop(str(exc))
                raise
        self._invalidate_settings()
        return self.snapshot()

    def restore(self, duration_s=4., disabled_reset=False):
        if not self.locked or self.active or self.record is None:
            raise RuntimeError('Restore requires an inactive experiment with a valid saved intent')
        if disabled_reset:
            self.b.raw.require_disabled_tuning()
            self.b._set_holding_damping(self.record['original_kd'])
            if self.varying_stiffness:self.b._set_holding_stiffness(self.record['kp'])
            self._finish_restore('restored_disabled')
        else:
            value = self._observe()
            if self._anchor(value) != self.record['anchor']:
                raise RuntimeError('Explicit restore cannot change the saved hold target or frames')
            self._prepare_ramp(value,self.record['original_kd'],duration_s,True,
                               self.record['kp'] if self.varying_stiffness else None)
            if self.monitored_recovery:
                self.b.configure_velocity_guard(None)
                self.b.configure_velocity_guard(.02)
                self.c._velocity_guard_event=None
            self.active, self.status, self.error = True, 'restoring', None
            self._invalidate_settings()
        return self.snapshot()

    def _finish_restore(self, status='restored'):
        record = dict(self.record,requires_restore=False,restored_unix=time.time())
        self._persist(record)  # Failure retains the in-memory lock and pending intent.
        if self.monitored_recovery:
            self.b.configure_velocity_guard(None)
            self.c._velocity_guard_event=None
        self.record = record
        self.locked = self.active = False
        self.status, self.error = status, None
        if status=='restored_disabled':self.confirmed,self.confirmed_kp,self.pending_since=None,None,None
        self._invalidate_settings()

    def _acceptance_evidence(self):
        """Additional identity required by operations with unchanged gains."""
        return {}

    def accept(self, experiment_id, target_kp, target_kd, native_identity, observation_s=5.):
        """Explicitly adopt a completed trial; no new gain/position command is issued.

        The durable trial remains locked until a fresh received-frame monitored
        hold window completes. Interrupted or unacknowledged trials still require
        restore. This is runtime configuration acceptance, not accuracy validation.
        """
        if (not self.locked or self.active or self.record is None
                or experiment_id != self.record['id']):
            raise RuntimeError('Acceptance requires this inactive saved gain experiment')
        completed = self.record.get('completed_transition')
        selected = dict(kp=list(_six(target_kp)),kd=list(_six(target_kd)))
        if (not isinstance(completed,dict) or completed.get('restoring') is not False
                or any(completed.get(k) != v for k,v in selected.items()) or self.error):
            raise RuntimeError('Only a recorded completed gain transition can be accepted')
        if (type(observation_s) not in (int,float) or not math.isfinite(observation_s)
                or not 5 <= observation_s <= 20 or not self.b.velocity_guard_available):
            raise ValueError('Acceptance requires 5..20 seconds and received-frame monitoring')
        witness = NativeGainWitness(native_identity)
        witness.check()
        value = self._observe()
        if (self._anchor(value) != self.record['anchor'] or not self._acknowledged(value)
                or not near(selected['kp'],self.b.raw.kp) or not near(selected['kd'],self.b.raw.kd)
                or max(map(abs,value['motor_velocity'])) > .005):
            raise RuntimeError('Acceptance requires the confirmed unchanged stationary trial hold')
        monitor = self.b.velocity_guard_status()
        if monitor['armed'] and (not (self.frame_monitored or self.varying_stiffness or self.derating) or monitor['limit_rad_s'] != self.monitor_limit
                                 or monitor['event'] is not None):
            raise RuntimeError('Unrelated or faulted velocity monitor cannot be accepted')
        request = dict(experiment_id=experiment_id,**selected,native_identity=copy.deepcopy(native_identity),
                       observation_s=float(observation_s),requested_unix=time.time(),
                       scope='runtime gain acceptance; not physical accuracy or collision validation')
        request.update(self._acceptance_evidence())
        record = dict(self.record,acceptance_requested=request)
        self._persist(record)
        self.record = record
        self.acceptance = request
        self.acceptance_witness = witness
        self.acceptance_measured = list(value['state']['positions'])
        self.acceptance_motor = list(value['motor_positions'])
        self.acceptance_effort = list(value['state']['efforts'])
        self.acceptance_started = None
        self.acceptance_requested_at = self.clock()
        self.active = self.accepting = True
        self.status,self.error = 'verifying_acceptance',None
        try:
            if monitor['armed'] and monitor['limit_rad_s'] != .02:
                self.b.configure_velocity_guard(None)
            if not monitor['armed'] or monitor['limit_rad_s'] != .02:
                self.b.configure_velocity_guard(.02)
            self.acceptance_generation = self.b.velocity_guard_status()['generation']
        except Exception as exc:
            self.stop(str(exc))
            raise
        self._invalidate_settings()
        return self.snapshot()

    def _acceptance_tick(self, now):
        try:
            self.acceptance_witness.check()
            monitor = self.b.velocity_guard_status()
            if (not monitor['armed'] or monitor['limit_rad_s'] != .02
                    or monitor['generation'] != self.acceptance_generation or monitor['event'] is not None):
                raise RuntimeError('Gain acceptance velocity monitoring failed or changed')
            if not monitor['ready']:
                if self.clock()-self.acceptance_requested_at > 1:
                    raise RuntimeError('Gain acceptance feedback acknowledgement timed out')
                return
            value = self._observe()
            if any(self.acceptance.get(k)!=v for k,v in self._acceptance_evidence().items()):
                raise RuntimeError('Acceptance endpoint identity changed')
            if (self._anchor(value) != self.record['anchor'] or not self._acknowledged(value)
                    or not near(self.b.raw.kp,self.acceptance['kp'])
                    or not near(self.b.raw.kd,self.acceptance['kd'])):
                raise RuntimeError('Gain acceptance held commands changed')
            if (not near(value['state']['positions'],self.acceptance_measured,.002)
                    or not near(value['motor_positions'],self.acceptance_motor,.002)
                    or not near(value['state']['efforts'],self.acceptance_effort,.3)):
                raise RuntimeError('Gain acceptance stationary observation exceeded bounds')
            if self.acceptance_started is None:self.acceptance_started=now
            elapsed = now-self.acceptance_started
            self.acceptance['observed_s'] = elapsed
            if elapsed < self.acceptance['observation_s']:return
            accepted = dict(self.acceptance,completed_unix=time.time(),monitor=copy.deepcopy(monitor))
            # Clearing the monitor cannot change the held actuator command. A
            # persistence failure keeps the ordinary-control lock in memory and
            # the previous recovery intent on disk; never silently resume motion.
            self.b.configure_velocity_guard(None)
            record = dict(self.record,requires_restore=False,accepted=accepted)
            self._persist(record)
            self.record = record
            self.c._velocity_guard_event = None
            self.active = self.accepting = self.locked = False
            self.status,self.error = 'accepted',None
            self._invalidate_settings()
        except Exception as exc:
            self.stop(str(exc))
            raise

    def physical_teach_interrupted(self, generation):
        # Preserve the old recovery record, but never restore it across a physical takeover.
        if self.path.exists():
            archive = self.path.with_name(self.path.name + '.physical-teach-' + str(time.time_ns()))
            self.path.replace(archive)
        self.active = self.accepting = self.locked = False
        self.status, self.error = 'interrupted_by_physical_teach', 'Physical teaching button took control'
        self._invalidate_settings()

    def stop(self, reason='stopped'):
        if self.active:
            self.active = False
            self.accepting = False
            self.status, self.error = 'held_requires_restore', reason
            self._invalidate_settings()
        # No rollback, command or file update: durable original intent remains.

    def _output_guard(self, value, proposed, proposed_kp=None):
        from piper_x_driver import _core
        d = value['state']['extra']['driver']
        kp, gravity = _six(d['applied_kp']), _six(d['gravity_torque'])
        requested = _six(self._gains(value)['kp'])
        factor = [math.sqrt(a/b) for a,b in zip(kp,requested)]
        if any(round(k/(s*500/4095)) < 1 for k,s in zip(kp,_core.MIT_GAIN_SCALE)):
            raise RuntimeError('Positive quantized stiffness required for active impedance')
        offset = [g/k for g,k in zip(gravity,kp)]
        if any(abs(x) >= 1 for x in offset):
            raise RuntimeError('Clipped gravity offsets are unsupported in damping trial')
        target = [q+o for q,o in zip(value['actuator'],offset)]
        if any(abs(x) >= 12.5 for x in target):
            raise RuntimeError('Clipped wire positions are unsupported in damping trial')
        def encode(kd):
            applied = [k*f for k,f in zip(kd,factor)]
            if any(k < 2*s*10/4095 for k,s in zip(applied,_core.MIT_GAIN_SCALE)):
                raise RuntimeError('Damping would cross the active-impedance quantization boundary')
            return _core.encode_mit_command(target,[0.]*6,list(kp),applied,[0.]*6,offset)
        if proposed_kp is None:
            baseline=self.record
            # A downward extension retains the first trial's intercept bound.
            if baseline['schema_version']==11:baseline=baseline['bounded_source']
            while baseline['schema_version']==10:baseline=baseline['predecessor']
            previous, candidate, original = [encode(k) for k in (self.b.raw.kd,proposed,baseline['original_kd'])]
        else:
            config=d['configuration']
            q=value['state']['positions']
            factors=[_core.adaptive_stiffness_scale(t-p,d['s_a_applied'],config['adaptive_stiffness_b'],
                                                   config['adaptive_stiffness_power']) for t,p in zip(value['actuator'],q)]
            def encode_stiffness(requested_kp):
                applied_kp=[min(500.,k*f) for k,f in zip(requested_kp,factors)]
                applied_kd=[k*math.sqrt(a/b) for k,a,b in zip(proposed,applied_kp,requested_kp)]
                offsets=[g/k for g,k in zip(gravity,applied_kp)]
                positions=[p+g for p,g in zip(value['actuator'],offsets)]
                if (any(k>=500 or round(k/(s*500/4095))<1 for k,s in zip(applied_kp,_core.MIT_GAIN_SCALE))
                        or any(k>=100 or k<2*s*10/4095 for k,s in zip(applied_kd,_core.MIT_GAIN_SCALE))
                        or any(abs(g)>=1 for g in offsets) or any(abs(p)>=12.5 for p in positions)):
                    raise RuntimeError('Stiffness trial crosses a native saturation or quantization boundary')
                return _core.encode_mit_command(positions,[0.]*6,applied_kp,applied_kd,[0.]*6,offsets)
            previous,candidate,original=[encode_stiffness(k) for k in (self.b.raw.kp,proposed_kp,self.record['kp'])]
        self._output_change_guard(value,previous,candidate,original)

    def _output_change_guard(self,value,previous,candidate,original):
        # Live measured velocity plus sensitivity envelope, all at the SAME feedback.
        changes, totals = [], []
        for velocity in (value['motor_velocity'],[.02]*6,[-.02]*6):
            efforts = [equivalent_effort(p,value['motor_positions'],velocity) for p in (previous,candidate,original)]
            changes.extend(abs(a-b) for a,b in zip(efforts[1],efforts[0]))
            totals.extend(abs(a-b) for a,b in zip(efforts[1],efforts[2]))
        metrics = dict(max_step_equivalent_nm=max(changes),max_baseline_equivalent_nm=max(totals),
                       scope='protocol calculation; not measured contact force')
        if max(changes) > .01 or max(totals) > .1:
            raise RuntimeError('Damping trial protocol output change exceeded bounds')
        self.guard_metrics = metrics

    def tick(self, now):
        if not self.locked:
            return
        # The scheduler samples before acquiring the controller lock. A wait
        # there must neither consume a future command's acknowledgement window
        # nor postpone an already pending deadline.
        now = self.clock()
        if self.accepting:
            return self._acceptance_tick(now)
        if not self.active:
            if self.status=='held_requires_restore' and self.monitored_recovery:
                guard=self.b.velocity_guard_status()
                if not guard['armed'] or guard['limit_rad_s']!=self.monitor_limit or guard['event'] is not None:
                    raise RuntimeError('Gain hold velocity monitor stopped or lost')
                if not guard['ready']:return
            value = self._observe()
            if self.record is None or self._anchor(value) != self.record['anchor']:
                raise RuntimeError('Interrupted damping hold requires matching saved target/configuration')
            if self._acknowledged(value):
                self.confirmed,self.pending_since = list(self.b.raw.kd),None
                self.confirmed_kp=list(self.b.raw.kp)
            return
        if self.active:
            try:
                if self.monitored_recovery:
                    guard=self.b.velocity_guard_status()
                    if not guard['armed'] or guard['limit_rad_s']!=self.monitor_limit or guard['event'] is not None:
                        raise RuntimeError('Gain trial velocity monitor stopped or lost')
                    if not guard['ready']:return
                value = self._observe()
                self._check_anchor(value)
                now = self.clock()
                if now-self.started > 3*self.duration+2:
                    raise RuntimeError('Damping transition deadline exceeded')
                if not self._acknowledged(value):
                    if self.pending_since is None or now-self.pending_since > .15:
                        raise RuntimeError('Native damping acknowledgement missing')
                    return
                self.confirmed = list(self.b.raw.kd)
                self.confirmed_kp = list(self.b.raw.kp)
                self.pending_since = None
                if self.fraction >= 1:
                    if self.restoring:self._finish_restore()
                    else:
                        record = dict(self.record,completed_transition=dict(
                            restoring=False,kp=list(self.b.raw.kp),kd=list(self.b.raw.kd),
                            completed_unix=time.time()))
                        self._persist(record)
                        self.record = record
                        self.active,self.status = False,'held_requires_restore'
                    return
                if self.gain_observation is not None:
                    if now-self.last_advance < self.sequence_interval:return
                    next_index=self.sequence_index+(1 if self.sequence_end>self.sequence_index else -1)
                    proposed=list(self.gain_observation['candidates'][next_index]['kd'])
                    proposed_kp=(list(self.gain_observation['candidates'][next_index]['kp'])
                                 if self.varying_stiffness else None)
                    fraction=abs(next_index-self.sequence_start)/self.sequence_steps
                else:
                    proposed_kp=None
                    step = min(.02,max(0.,now-self.last_advance))/self.duration
                    fraction = min(1.,self.fraction+step)
                    proposed = (list(self.target) if fraction >= 1 else
                                [a+(b-a)*fraction for a,b in zip(self.start_kd,self.target)])
                self._output_guard(value,proposed,proposed_kp)
                # Pure output checks may take time. Count the unchanged 150 ms
                # from initiating publication, including a failed/slow publish.
                self.pending_since = self.clock()
                if proposed_kp is None:self.b.command_holding_damping(proposed)
                else:self.b.command_holding_damping(proposed,kp_values=proposed_kp)
                self.fraction,self.last_advance = fraction,self.pending_since
                if self.gain_observation is not None:self.sequence_index=next_index
                return True
            except Exception as exc:
                self.stop(str(exc))
                raise
