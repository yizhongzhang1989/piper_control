"""Explicit one-axis damping reduction for a bounded oscillating frozen hold.

This separate recovery contract does not relax stationary gain experiments.
Only positive damping decreases; stop and restart retain the last gain. Returning
to the original (potentially unstable) gain is deliberately unsupported.
"""
from __future__ import annotations

import copy
import math
import time
import uuid

from .backends.hold_gain_preflight import _six, equivalent_effort
from .holding_damping import HoldingDamping, near


def derating_candidates(kp, original_kd, target_kd, duration_s):
    kp, original, target = map(_six,(kp,original_kd,target_kd))
    changes=[a-b for a,b in zip(original,target)]
    if (type(duration_s) not in (int,float) or not math.isfinite(duration_s)
            or not 2 <= duration_s <= 30
            or any(not 0 < k < 500 for k in kp)
            or any(not .0001 <= k < 100 for k in original+target)
            or sum(v != 0 for v in changes) != 1
            or any(not 0 <= v <= 6 for v in changes)
            or max(changes)/duration_s > .2
            or any(b < .1 for a,b in zip(original,target) if a != b)):
        raise ValueError('Derating requires one positive damping decrease, floor 0.1, delta <=6, rate <=0.2/s, duration 2..30s')
    steps=math.ceil(duration_s/.04)
    if max(changes)/steps <= 1e-5:
        raise ValueError('Derating candidates too close for independent recognition')
    values=[list(original)]+[[a+(b-a)*i/steps for a,b in zip(original,target)]
                             for i in range(1,steps)]+[list(target)]
    return [dict(kp=list(kp),kd=kd) for kd in values]


def bounded_velocity_limits(axis,values=None):
    if values is None:
        values=[.02]*6;values[axis]=.9
    values=list(_six(values))
    if values[axis] != .9 or any(not .005 <= v <= .2 for i,v in enumerate(values) if i!=axis):
        raise ValueError('Derating velocity envelope requires 0.9 on selected axis and 0.005..0.2 on others')
    return values


def record_velocity_limits(record):
    limits=record['derating_limits']
    return bounded_velocity_limits(limits['axis'],limits.get('velocity_rad_s'))


def validate_derating_intent(record,depth=0):
    if record['schema_version'] == 11:
        from .bounded_derating_adoption import validate_record
        validate_record(record)
        return validate_derating_intent(record['bounded_source'], depth)
    evidence=record['gain_observation'];limits=record['derating_limits']
    candidates=derating_candidates(record['kp'],record['original_kd'],
                                   evidence['target_kd'],evidence['duration_s'])
    axis=next(i for i,(a,b) in enumerate(zip(record['original_kd'],evidence['target_kd'])) if a != b)
    if ('target_kp' in evidence or record['motor_velocity_limit'] != .9
            or type(limits['axis']) is not int or limits['axis'] != axis
            or limits['displacement_rad'] != .005
            or any(not 0 < v <= 20 for v in _six(limits['effort_nm']))
            or not isinstance(record['anchor']['hold_reference'],dict)):
        raise ValueError('Invalid damping derating limits or frozen reference')
    if record['schema_version']==5:
        if limits['other_velocity_rad_s'] != .02 or 'velocity_rad_s' in limits:
            raise ValueError('Schema 5 retains the original nonselected velocity limit')
    elif 'velocity_rad_s' not in limits or 'other_velocity_rad_s' in limits:
        raise ValueError('Schema 6 requires explicit per-axis velocity limits')
    record_velocity_limits(record)
    for key in ('motor_positions','output_positions'):_six(record['physical_anchor'][key])
    if record['schema_version']==10:
        from .holding_damping import validate_intent_record
        previous=validate_intent_record(record['predecessor'],record['identity'],depth+1)
        completed=previous.get('completed_transition')
        if (previous['schema_version'] not in (5,6,10) or not previous['requires_restore']
                or previous['id']==record['id'] or not isinstance(completed,dict)
                or record['original_kd'] != completed['kd']
                or any(record[k] != previous[k] for k in ('anchor','physical_anchor','kp'))
                or record_velocity_limits(record) != record_velocity_limits(previous)
                or limits['axis'] != previous['derating_limits']['axis']
                or limits['effort_nm'] != previous['derating_limits']['effort_nm']
                or evidence['native_identity'] != previous['gain_observation']['native_identity']):
            raise ValueError('Downward extension changed the original frozen hold or recovery limits')
    elif 'predecessor' in record:
        raise ValueError('Derating ancestry requires schema 10')
    baseline=record.get('baseline_confirmation')
    if baseline is not None:
        if (type(baseline['observed_s']) not in (int,float)
                or not math.isfinite(baseline['observed_s']) or baseline['observed_s'] < 1
                or type(baseline['samples']) is not int or baseline['samples'] < 50):
            raise ValueError('Invalid derating baseline confirmation')
    if record.get('completed_transition') is not None and baseline is None:
        raise ValueError('Completed derating requires its baseline confirmation')
    if not record['requires_restore'] and record.get('accepted') is None:
        raise ValueError('Derating can only be unlocked by stationary acceptance')
    return candidates


class RecoverableHoldingDamping(HoldingDamping):
    def start(self,*args,**kwargs):
        self.require_clear()
        saved=self.record
        self.record=None
        try:return super().start(*args,**kwargs)
        finally:
            if not self.locked:self.record=saved

    @property
    def derating(self):
        return bool(getattr(self,'_starting_derating',False) or
                    self.record and self.record['schema_version'] in (5,6,10,11))

    @property
    def monitored_recovery(self):
        return self.derating or super().monitored_recovery

    @property
    def bounded_monitoring(self):
        # The observation contract belongs to the durable transaction, not to
        # this controller object's lifetime or an earlier accepted experiment.
        return bool(self.record and self.record['schema_version'] == 11)

    @property
    def monitor_limit(self):
        if self.bounded_monitoring:return .18
        return .9 if self.derating else .02

    @property
    def observation_velocity_limit(self):
        if self.bounded_monitoring:return .18
        return .9 if self.derating and not self.accepting else .02

    def _observe(self):
        value=super()._observe()
        if self.derating:
            d=value['state']['extra']['driver']
            if ('mit_target_kp' not in d or 'mit_target_kd' not in d or d['s_a_applied'] != 0
                    or value['state']['extra'].get('feedback_reconstruction')
                    # Attach-only hardware does not own a subprocess handle,
                    # so driver_pid is None. The explicit witness still checks
                    # the separately qualified process on every observation.
                    or value['state']['extra'].get('driver_pid') not in (None,self.gain_observation['native_identity']['pid'])):
                raise RuntimeError('Derating requires retained native gains, zero adaptive scale and raw feedback')
            if self.record and self.record['schema_version'] in (5,6,10,11):
                self._check_physical_bounds(value)
        return value

    def _identify_gains(self,value):
        if not self.derating:return super()._identify_gains(value)
        d=value['state']['extra']['driver']
        pair=dict(kp=list(_six(d['mit_target_kp'])),kd=list(_six(d['mit_target_kd'])))
        # Native retained request fields avoid reconstructing gains from moving
        # feedback. Adaptive scaling is forbidden in this recovery contract.
        if (d['s_a_applied'] != 0 or not near(pair['kp'],d['applied_kp'])
                or not near(pair['kd'],d['applied_kd'])):
            raise RuntimeError('Derating requires unscaled confirmed native retained gains')
        matches=[i for i,p in enumerate(self.gain_observation['candidates']) if p==pair]
        if len(matches)!=1:raise RuntimeError('Native gains are outside the saved derating command set')
        return dict(pair,index=matches[0],source='native_retained_fields')

    def _anchor(self,value):
        anchor=super()._anchor(value)
        if self.derating:anchor['hold_reference']=copy.deepcopy(self.b.hold_reference_status())
        return anchor

    def _check_physical_bounds(self,value):
        limits=self.record['derating_limits'];anchor=self.record['physical_anchor']
        if (not near(value['state']['positions'],anchor['output_positions'],limits['displacement_rad'])
                or not near(value['output_positions'],anchor['output_positions'],limits['displacement_rad'])
                or not near(value['motor_positions'],anchor['motor_positions'],limits['displacement_rad'])):
            raise RuntimeError('Derating displacement exceeded the original 0.005 rad envelope')
        for speed,velocity,effort,limit,velocity_limit in zip(value['motor_velocity'],
                value['state']['velocities'],value['state']['efforts'],limits['effort_nm'],record_velocity_limits(self.record)):
            if abs(effort)>limit:raise RuntimeError('Derating measured effort exceeded explicit limit')
            if max(abs(speed),abs(velocity)) > velocity_limit:
                raise RuntimeError('Derating axis velocity exceeded its declared envelope')

    def _check_anchor(self,value):
        if not self.derating:return super()._check_anchor(value)
        if self._anchor(value) != self.record['anchor']:
            raise RuntimeError('Derating frozen target, reference, compensation, frames or native settings changed')
        self._check_physical_bounds(value)

    def extend_derating(self,target_kd,duration_s,native_identity,effort_limits,resume_id,velocity_limits):
        """Continue below an unaccepted endpoint without unlocking or reanchoring."""
        if (self.active or not self.locked or not self.derating or self.record is None
                or resume_id != self.record['id']):
            raise RuntimeError('Extension requires this inactive locked derating transaction')
        previous=copy.deepcopy(self.record)
        if previous['schema_version'] == 11:
            raise RuntimeError('A bounded adoption request must finish before another damping extension')
        completed=previous.get('completed_transition')
        if (not isinstance(completed,dict) or completed.get('restoring') is not False
                or completed['kd'] != list(self.b.raw.kd)):
            raise RuntimeError('Extension requires the exact completed unaccepted endpoint')
        limits=previous['derating_limits']
        if (native_identity != previous['gain_observation']['native_identity']
                or list(effort_limits) != limits['effort_nm']
                or bounded_velocity_limits(limits['axis'],velocity_limits) != record_velocity_limits(previous)):
            raise RuntimeError('Extension cannot change native identity or recovery limits')
        candidates=derating_candidates(previous['kp'],self.b.raw.kd,target_kd,duration_s)
        axis=next(i for i,(a,b) in enumerate(zip(self.b.raw.kd,target_kd)) if a!=b)
        if axis != limits['axis']:
            raise RuntimeError('Extension must reduce damping on the original selected axis')
        value=self._observe()
        self._check_anchor(value)
        if not self._acknowledged(value):
            raise RuntimeError('Extension requires confirmed native endpoint gains')
        record=dict(schema_version=10,id=uuid.uuid4().hex,identity=self.identity(),
                    original_kd=list(self.b.raw.kd),kp=copy.deepcopy(previous['kp']),
                    anchor=copy.deepcopy(previous['anchor']),requires_restore=True,created_unix=time.time(),
                    gain_observation=dict(kind='declared_native_output',native_identity=copy.deepcopy(native_identity),
                        duration_s=duration_s,target_kd=list(target_kd),candidates=candidates),
                    motor_velocity_limit=.9,derating_limits=copy.deepcopy(limits),
                    physical_anchor=copy.deepcopy(previous['physical_anchor']),predecessor=previous)
        record['derating_limits'].pop('other_velocity_rad_s',None)
        record['derating_limits']['velocity_rad_s']=record_velocity_limits(previous)
        # Retain the original displacement anchor and every failed predecessor;
        # a new endpoint is never represented as acceptance of the old one.
        validate_derating_intent(record)
        self.record=record
        self.gain_observation=copy.deepcopy(record['gain_observation'])
        self.witness=None
        self.status,self.error='recovery_required',None
        try:self._persist(record)
        except Exception as exc:
            self.error=str(exc)
            raise
        return self.start_derating(target_kd,duration_s,native_identity,effort_limits,
                                   record['id'],velocity_limits)

    def start_derating(self,target_kd,duration_s,native_identity,effort_limits,resume_id=None,velocity_limits=None):
        if self.active:raise RuntimeError('Derating is already active')
        if self.record and self.record['schema_version'] == 11 and self.locked:
            raise RuntimeError('Use a fresh explicit bounded adoption observation for this completed endpoint')
        if not self.b.velocity_guard_available:raise RuntimeError('Derating requires received-frame velocity monitoring')
        saved=self.record
        if resume_id is None:
            self.require_clear()
            candidates=derating_candidates(self.b.raw.kp,self.b.raw.kd,target_kd,duration_s)
            axis=next(i for i,(a,b) in enumerate(zip(self.b.raw.kd,target_kd)) if a!=b)
            velocity_limits=bounded_velocity_limits(axis,velocity_limits)
            effort_limits=list(_six(effort_limits))
            if any(not 0 < v <= min(20,m) for v,m in zip(effort_limits,self.c.model.effort)):
                raise ValueError('Explicit positive effort limits must be <=20 Nm and model limits')
            self._starting_derating=True
            self.record=None
            self.gain_observation=dict(kind='declared_native_output',native_identity=copy.deepcopy(native_identity),
                duration_s=duration_s,target_kd=list(target_kd),candidates=candidates)
            self.witness=None
        else:
            if not self.locked or not self.derating or self.record['id'] != resume_id:
                raise RuntimeError('Resume requires this locked saved derating transaction')
            evidence=self.record['gain_observation']
            velocity_limits=bounded_velocity_limits(self.record['derating_limits']['axis'],velocity_limits)
            if (list(target_kd) != evidence['target_kd'] or native_identity != evidence['native_identity']
                    or duration_s != evidence['duration_s'] or list(effort_limits) != self.record['derating_limits']['effort_nm']
                    or velocity_limits != record_velocity_limits(self.record)):
                raise RuntimeError('Resume cannot change the saved derating target, identity or limits')
            self.gain_observation=copy.deepcopy(evidence)
        try:
            value=self._observe()
            if not self._acknowledged(value):raise RuntimeError('Current native damping is not confirmed')
            if resume_id is None:
                axis=next(i for i,(a,b) in enumerate(zip(self.b.raw.kd,target_kd)) if a != b)
                record=dict(schema_version=6,id=uuid.uuid4().hex,identity=self.identity(),
                    original_kd=list(self.b.raw.kd),kp=list(self.b.raw.kp),anchor=self._anchor(value),
                    requires_restore=True,created_unix=time.time(),gain_observation=copy.deepcopy(self.gain_observation),
                    motor_velocity_limit=.9,derating_limits=dict(axis=axis,displacement_rad=.005,
                        velocity_rad_s=velocity_limits,effort_nm=effort_limits),
                    physical_anchor=dict(motor_positions=list(value['motor_positions']),
                                         output_positions=list(value['state']['positions'])))
                validate_derating_intent(record)
                self.record=record
                self._check_physical_bounds(value)
                # Durable recovery metadata precedes monitoring and all gain changes.
                try:self._persist(record)
                except Exception:
                    # A directory fsync can fail after rename: retain the lock.
                    self.locked=True;self.status='recovery_required'
                    raise
                self.locked=True
            self._check_anchor(value)
            values=self.gain_observation['candidates']
            indexes=[i for i,pair in enumerate(values) if near(pair['kp'],self.b.raw.kp) and near(pair['kd'],self.b.raw.kd)]
            if len(indexes)!=1:raise RuntimeError('Current gain is outside the saved derating command set')
            if self.record.get('completed_transition') is not None and indexes[0] != len(values)-1:
                raise RuntimeError('Completed derating must retain its exact endpoint before recovery')
            self.start_kd=list(self.b.raw.kd);self.start_kp=list(self.b.raw.kp)
            self.target=list(target_kd);self.target_kp=list(self.b.raw.kp)
            self.confirmed=list(self.start_kd);self.confirmed_kp=list(self.start_kp)
            self.sequence_start=self.sequence_index=indexes[0];self.sequence_end=len(values)-1
            self.sequence_steps=self.sequence_end-self.sequence_start
            self.sequence_interval=duration_s/(len(values)-1)
            self.duration=duration_s;self.restoring=False;self.fraction=0. if self.sequence_steps else 1.
            self.pending_since=None;self.accepting=False;self.acceptance=None
            self.started=self.last_advance=self.clock()
            self.baseline_started=None;self.baseline_samples=0;self.baseline_tx=None
            self.active=True;self.status='observing_derating_baseline';self.error=None
            try:
                if resume_id is not None:self.b.configure_velocity_guard(None)
                self.b.configure_velocity_guard(.9)
                self.c._velocity_guard_event=None
                self.derating_generation=self.b.velocity_guard_status()['generation']
            except Exception as exc:
                self.stop(str(exc));raise
            self._invalidate_settings()
            return self.snapshot()
        finally:
            self._starting_derating=False
            if not self.locked:
                self.record=saved
                self.gain_observation=None if saved is None else saved.get('gain_observation')
                self.witness=None

    def restore(self,*args,**kwargs):
        if self.derating:
            raise RuntimeError('Derating never restores potentially unstable higher damping; explicitly resume downward or accept a completed endpoint')
        return super().restore(*args,**kwargs)

    def accept(self,*args,**kwargs):
        if self.record and self.record['schema_version'] == 11:
            raise RuntimeError('Use explicit bounded adoption for this saved observation contract')
        if self.derating:
            value=self._observe()
            self._check_anchor(value)
            if max(map(abs,value['state']['velocities'])) > .005:
                raise RuntimeError('Derating acceptance requires a stationary output baseline')
        return super().accept(*args,**kwargs)

    def adopt_bounded(self,experiment_id,target_kp,target_kd,native_identity,observation_s=300.):
        from .bounded_derating_adoption import start
        return start(self,experiment_id,target_kp,target_kd,native_identity,observation_s)

    def _acceptance_tick(self,now):
        if self.record and self.record['schema_version'] == 11:
            from .bounded_derating_adoption import tick
            return tick(self,now)
        return super()._acceptance_tick(now)

    def _output_change_guard(self,value,previous,candidate,original):
        if not self.derating:return super()._output_change_guard(value,previous,candidate,original)
        # Bound each wire step throughout the recovery envelope. Total damping
        # slope reduction is intentional; only the zero-speed intercept is kept
        # within the stationary 0.1 Nm bound. This is not a contact-force estimate.
        changes=[]
        for velocity in (value['motor_velocity'],[.9]*6,[-.9]*6):
            a,b=[equivalent_effort(p,value['motor_positions'],velocity) for p in (previous,candidate)]
            changes.extend(abs(x-y) for x,y in zip(a,b))
        a,b=[equivalent_effort(p,value['motor_positions'],[0.]*6) for p in (candidate,original)]
        intercept=max(abs(x-y) for x,y in zip(a,b))
        self.guard_metrics=dict(max_step_equivalent_nm=max(changes),max_zero_velocity_intercept_nm=intercept,
                               scope='protocol calculation; not measured contact force')
        if max(changes)>.01 or intercept>.1:
            raise RuntimeError('Derating wire-step or zero-velocity intercept exceeded bounds')

    def tick(self,now):
        if not self.derating:return super().tick(now)
        if self.active and not self.accepting:
            try:
                monitor=self.b.velocity_guard_status()
                if (not monitor['armed'] or monitor['limit_rad_s'] != .9 or monitor['event'] is not None
                        or monitor['generation'] != self.derating_generation):
                    raise RuntimeError('Derating received-frame velocity monitor changed or failed')
                if not monitor['ready']:
                    if now-self.started>1:raise RuntimeError('Derating monitor readiness timed out')
                    return
                if self.status=='observing_derating_baseline':
                    value=self._observe();self._check_anchor(value)
                    if not self._acknowledged(value):raise RuntimeError('Derating baseline gains changed')
                    tx=value['state']['extra']['driver']['can_tx_frames']
                    if type(tx) is not int or tx<0 or self.baseline_tx is not None and tx<self.baseline_tx:
                        raise RuntimeError('Derating native publication counter invalid')
                    if tx != self.baseline_tx:
                        self.baseline_tx=tx;self.baseline_samples+=1
                        if self.baseline_started is None:self.baseline_started=now
                    if now-self.started>3:raise RuntimeError('Derating baseline observation timed out')
                    if self.baseline_started is None or now-self.baseline_started<1 or self.baseline_samples<50:return
                    record=dict(self.record,baseline_confirmation=dict(observed_s=now-self.baseline_started,
                                                                        samples=self.baseline_samples))
                    self._persist(record);self.record=record
                    self.started=self.last_advance=now;self.status='ramping'
                    return
            except Exception as exc:
                self.stop(str(exc));raise
        return super().tick(now)
