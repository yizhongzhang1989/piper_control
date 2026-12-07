"""Leased, recoverable stiffness changes paired with a support reference.

The native keeper remains the sole CAN writer. Each pair and its tracking
checkpoint are saved before publication. Stop freezes progression; explicit
resume or return follows the saved pairs and never recaptures measured joints.
"""
from __future__ import annotations

import copy
import math
import time
import uuid

from .backends.hold_gain_preflight import _six, equivalent_effort
from .backends.load_preserving_stiffness import encode_supported_hold
from .backends.paired_hold_checkpoint import validate_checkpoint_set, identify_pair
from .backends.paired_hold_worker import (
    prepare_checkpoint_set_isolated as prepare_checkpoint_set,
    prepare_damping_checkpoint_set_isolated,
)
from .backends.hold_effort_worker import prepare_effort_checkpoint_set_isolated
from .damping_derating import RecoverableHoldingDamping
from .holding_damping import near


LIMITS = dict(displacement_rad=.002, velocity_rad_s=.02, effort_change_nm=.3,
              step_equivalent_nm=.01, baseline_equivalent_nm=.1)


def validate_paired_intent(record, *, checkpoint_set_validated=False):
    paired = (record['paired_checkpoints'] if checkpoint_set_validated
              else validate_checkpoint_set(record['paired_checkpoints']))
    before = paired['checkpoint_before']; inputs = paired['inputs']; evidence = record['gain_observation']
    effort = record['schema_version'] == 8
    damping = record['schema_version'] == 12
    target_kp = inputs['kp'] if effort or damping else inputs['target_kp']
    target_kd = inputs['target_kd'] if damping else inputs['kd']
    if (record['schema_version'] not in (7,8,12) or paired['version'] != (3 if damping else 2 if effort else 1)
            or record['id'] != paired['transaction_id'] or record['motor_velocity_limit'] != .02
            or record['paired_limits'] != LIMITS or record['kp'] != inputs['kp']
            or record['original_kd'] != inputs['kd'] or evidence['target_kd'] != target_kd
            or evidence['native_identity'] != paired['native_identity']
            or evidence['target_kp'] != target_kp or evidence['duration_s'] != inputs['duration_s']
            or any(record['identity'][k] != before[k] for k in ('namespace','can_port'))
            or any(record['anchor'][k] != before[v] for k,v in (
                ('nominal','nominal_target'),('actuator','actuator_target'),('offset','offset'),('bias','tracking_bias')))
            or record['anchor']['hold_reference']['reference'] != before['hold_reference']
            or record['anchor']['hold_reference']['revision'] != before['hold_reference_revision']
            or record['anchor']['hold_reference']['context'] != before['hold_reference_context']
            or record['physical_anchor']['motor_positions'] != inputs['motor_positions']
            or any(not 0 < v <= 20 for v in _six(record['effort_limits']))):
        raise ValueError('Paired intent anchors, gains or bounds are inconsistent')
    for key in ('motor_positions','output_positions','efforts'):_six(record['physical_anchor'][key])
    baseline = record.get('baseline_confirmation')
    if baseline is not None and (type(baseline['observed_s']) not in (int,float)
            or not math.isfinite(baseline['observed_s']) or baseline['observed_s'] < 1
            or type(baseline['samples']) is not int or baseline['samples'] < 50):
        raise ValueError('Invalid paired baseline evidence')
    if record.get('completed_transition') is not None and baseline is None:
        raise ValueError('Paired endpoint requires a confirmed baseline')
    if not record['requires_restore'] and record.get('accepted') is None and record.get('restored_unix') is None:
        raise ValueError('Paired lock can clear only after return or stationary acceptance')
    if effort or damping:
        endpoint = paired['candidates'][-1]
        for key in ('completed_transition','acceptance_requested','accepted'):
            saved = record.get(key)
            if saved is not None and (not isinstance(saved,dict)
                    or type(saved.get('pair_index')) is not int
                    or saved['pair_index'] != len(paired['candidates'])-1
                    or saved.get('actuator') != endpoint['checkpoint']['actuator_target']):
                raise ValueError('Paired endpoint evidence must identify the complete native pair')
    return [dict(kp=row['kp'],kd=row['kd']) for row in paired['candidates']]


class PairedHoldingStiffness(RecoverableHoldingDamping):
    @property
    def paired(self):
        return bool(getattr(self,'_starting_paired',False) or self.record and self.record['schema_version'] in (7,8,12))

    @property
    def reducing_effort(self):
        return bool(self.record and self.record['schema_version']==8)

    @property
    def pairing_damping(self):
        return bool(self.record and self.record['schema_version']==12)

    def snapshot(self):
        result = super().snapshot()
        if self.paired:
            result.update(kind=('load_preserving_damping' if self.pairing_damping else
                                'fixed_gain_effort_reduction' if self.reducing_effort else 'load_preserving_stiffness'),
                          requested_pair=getattr(self,'sequence_index',None),
                          confirmed_pair=getattr(self,'confirmed_index',None),
                          physical_precision_verified=False, physical_stopping_verified=False)
        return result

    def _identify_gains(self,value):
        if not self.paired:return super()._identify_gains(value)
        d = value['state']['extra']['driver']
        kp,kd = list(_six(d['mit_target_kp'])),list(_six(d['mit_target_kd']))
        if self.record and self.record['schema_version'] in (7,8,12):
            index = identify_pair(self.record['paired_checkpoints'],kp,kd,d['mit_target'])
        else:index = 0
        return dict(kp=kp,kd=kd,index=index,source='native_retained_pair')

    def _owns_observed_target(self,value,driver):
        if not self.paired or not self.record or self.record['schema_version'] not in (7,8,12):
            return super()._owns_observed_target(value,driver)
        observed = value['gain_observation']['index']
        requested = identify_pair(self.record['paired_checkpoints'],self.b.raw.kp,self.b.raw.kd,value['actuator'])
        allowed = {requested}
        if self.pending_since is not None:allowed.add(self.confirmed_index)
        return observed in allowed

    def _observe(self):
        value = super()._observe()
        if not self.paired:return value
        state=value['state']; d=state['extra']['driver']
        if (d['s_a_applied'] != 0 or state['extra'].get('feedback_reconstruction')
                or state['extra'].get('driver_pid') not in (None,self.gain_observation['native_identity']['pid'])
                or self.b._reconstruction is not None or self.b._mapping_learning_enabled
                or getattr(self.b.feedforward,'dynamics',None) is not None
                or any(self.b._last_velocity)
                or self.pending_since is None and not self.b.settling_damping_returned()):
            raise RuntimeError('Paired hold requires raw stationary feedback, fixed mapping and unscaled native gains')
        if not near(value['output_positions'],state['positions'],.0003):
            raise RuntimeError('Native and passive output feedback disagree')
        if self.record and self.record['schema_version'] in (7,8,12):self._check_physical(value)
        return value

    def _check_local_pair(self,value):
        paired=self.record['paired_checkpoints']
        index=identify_pair(paired,self.b.raw.kp,self.b.raw.kd,value['actuator'])
        if (self.b.paired_hold_checkpoint() != paired['candidates'][index]['checkpoint']
                or self.b.integral.limit != paired['integral_limit']):
            raise RuntimeError('Paired reference, nominal, integral or mapping changed')

    def _anchor(self,value):
        anchor=super()._anchor(value)
        if self.paired:
            if self.record and self.record['schema_version'] in (7,8,12):
                self._check_local_pair(value)
                anchor['actuator']=self.record['anchor']['actuator']
                anchor['hold_reference']=copy.deepcopy(self.record['anchor']['hold_reference'])
            else:anchor['hold_reference']=copy.deepcopy(self.b.hold_reference_status())
        return anchor

    def _check_physical(self,value):
        anchor=self.record['physical_anchor']
        if (not near(value['state']['positions'],anchor['output_positions'],.002)
                or not near(value['output_positions'],anchor['output_positions'],.002)
                or not near(value['motor_positions'],anchor['motor_positions'],.002)
                or not near(value['state']['efforts'],anchor['efforts'],.3)
                or any(abs(a)>b for a,b in zip(value['state']['efforts'],self.record['effort_limits']))):
            raise RuntimeError('Paired hold exceeded the original displacement or effort bounds')

    def _check_anchor(self,value):
        if not self.paired:return super()._check_anchor(value)
        if self._anchor(value) != self.record['anchor']:
            raise RuntimeError('Paired hold target, frames, compensation or native configuration changed')
        self._check_physical(value)

    def _acknowledged(self,value):
        result=super()._acknowledged(value)
        if self.paired:
            result=result and near(value['state']['extra']['driver']['mit_target'],value['actuator'])
            if self.pending_since is not None:
                result=result and value['state']['extra']['driver']['can_tx_frames']>self.pending_tx
        return result

    def stiffness_planning_request(self,target_kp,native_identity,effort_limits,reference_frames,duration_s):
        """Capture immutable pure-planner inputs while the controller owns its lock.

        Temporary observation context is restored before returning. No intent,
        gain, guard or native target is changed by preparation.
        """
        self.require_clear()
        if self.active or not self.b.velocity_guard_available:
            raise RuntimeError('Paired preparation requires an inactive monitored backend')
        if not isinstance(reference_frames,(list,tuple)) or len(reference_frames)!=6:
            raise ValueError('A new paired transaction requires six observed native reference frames')
        saved=(self.record,self.gain_observation,self.witness,getattr(self,'_starting_paired',False))
        try:
            self.record=None;self._starting_paired=True
            self.gain_observation=dict(kind='declared_native_output',native_identity=copy.deepcopy(native_identity),
                target_kp=list(_six(target_kp)),target_kd=list(self.b.raw.kd),duration_s=duration_s,
                candidates=[dict(kp=list(self.b.raw.kp),kd=list(self.b.raw.kd))])
            self.witness=None
            value=self._observe()
            if not self._acknowledged(value):raise RuntimeError('Current native pair is not confirmed')
            if max(map(abs,value['motor_velocity']+value['state']['velocities']))>.005:
                raise RuntimeError('Paired hold requires a stationary baseline')
            limits=list(_six(effort_limits))
            if any(not 0 < v <= min(20,m) for v,m in zip(limits,self.c.model.effort)):
                raise ValueError('Explicit effort limits must fit model limits and 20 Nm')
            inputs=dict(kp=list(self.b.raw.kp),kd=list(self.b.raw.kd),actuator=value['actuator'],
                gravity=value['state']['extra']['driver']['gravity_torque'],motor_positions=value['motor_positions'],
                reference_frames=reference_frames,duration_s=duration_s,target_kp=list(target_kp),candidate_limit=201)
            return copy.deepcopy(dict(inputs=inputs,checkpoint=self.b.paired_hold_checkpoint(),
                native_identity=native_identity,transaction_id=uuid.uuid4().hex,integral_limit=self.b.integral.limit))
        finally:
            self.record,self.gain_observation,self.witness,self._starting_paired=saved

    @staticmethod
    def compute_stiffness_plan(request):
        """Bounded pure work; caller must not hold controller/feedback ownership."""
        return prepare_checkpoint_set(**request)

    def start_paired(self,target_kp,native_identity,effort_limits,reference_frames=None,
                     duration_s=4.,resume_id=None,restore=False,*,prepared=None):
        return self._start_pair(target_kp,native_identity,effort_limits,reference_frames,
                                duration_s,resume_id,restore,prepared=prepared)

    def start_paired_damping(self,target_kd,native_identity,effort_limits,reference_frames=None,
                             duration_s=4.,resume_id=None,restore=False):
        return self._start_pair(list(self.b.raw.kp),native_identity,effort_limits,reference_frames,
                                duration_s,resume_id,restore,target_kd=list(_six(target_kd)))

    def start_effort(self,joint,target_equivalent_nm,native_identity,effort_limits,
                     reference_frames=None,duration_s=4.,resume_id=None,restore=False):
        if type(joint) is not int or not 1 <= joint <= 6:
            raise ValueError('Effort recovery joint must be an integer in 1..6')
        if type(target_equivalent_nm) not in (int,float) or not math.isfinite(target_equivalent_nm):
            raise ValueError('Effort recovery endpoint must be finite')
        return self._start_pair(list(self.b.raw.kp),native_identity,effort_limits,reference_frames,
                                duration_s,resume_id,restore,
                                effort=dict(joint=joint,target_equivalent_nm=target_equivalent_nm))

    def _start_pair(self,target_kp,native_identity,effort_limits,reference_frames,
                    duration_s,resume_id,restore,*,effort=None,target_kd=None,prepared=None):
        if type(restore) is not bool:raise ValueError('restore must be boolean')
        if prepared is not None and (resume_id is not None or restore or effort is not None or target_kd is not None):
            raise ValueError('Prepared input is only valid for a new stiffness transaction')
        if self.active:raise RuntimeError('Paired hold is already active')
        if not self.b.velocity_guard_available:raise RuntimeError('Paired hold requires received-frame monitoring')
        saved=self.record
        try:
            if resume_id is None:
                if restore:raise ValueError('Return requires a saved paired transaction id')
                if not isinstance(reference_frames,(list,tuple)) or len(reference_frames)!=6:
                    raise ValueError('A new paired transaction requires six observed native reference frames')
                self.require_clear();self.record=None;self._starting_paired=True
                self.gain_observation=dict(kind='declared_native_output',native_identity=copy.deepcopy(native_identity),
                    target_kp=list(_six(target_kp)),target_kd=list(self.b.raw.kd) if target_kd is None else target_kd,duration_s=duration_s,
                    candidates=[dict(kp=list(self.b.raw.kp),kd=list(self.b.raw.kd))])
                self.witness=None
                value=self._observe()
                if not self._acknowledged(value):raise RuntimeError('Current native pair is not confirmed')
                if max(map(abs,value['motor_velocity']+value['state']['velocities']))>.005:
                    raise RuntimeError('Paired hold requires a stationary baseline')
                limits=list(_six(effort_limits))
                if any(not 0 < v <= min(20,m) for v,m in zip(limits,self.c.model.effort)):
                    raise ValueError('Explicit effort limits must fit model limits and 20 Nm')
                inputs=dict(kp=list(self.b.raw.kp),kd=list(self.b.raw.kd),actuator=value['actuator'],
                    gravity=value['state']['extra']['driver']['gravity_torque'],motor_positions=value['motor_positions'],
                    reference_frames=reference_frames,duration_s=duration_s)
                if target_kd is not None:
                    inputs.update(target_kd=target_kd,candidate_limit=201)
                    prepare=prepare_damping_checkpoint_set_isolated
                elif effort is None:
                    inputs.update(target_kp=list(target_kp),candidate_limit=201)
                    prepare=prepare_checkpoint_set
                else:
                    inputs.update(effort)
                    prepare=prepare_effort_checkpoint_set_isolated
                checkpoint=self.b.paired_hold_checkpoint()
                if prepared is None:
                    transaction_id=uuid.uuid4().hex
                    paired=prepare(inputs,checkpoint,native_identity,
                                   transaction_id,integral_limit=self.b.integral.limit)
                else:
                    normalized=copy.deepcopy(inputs)
                    normalized['reference_frames']=[dict(can_id=f['can_id'],data=list(f['data']))
                                                     for f in normalized['reference_frames']]
                    if (prepared.get('version')!=1 or prepared.get('inputs')!=normalized
                            or prepared.get('checkpoint_before')!=checkpoint
                            or prepared.get('native_identity')!=native_identity
                            or prepared.get('integral_limit')!=self.b.integral.limit):
                        raise RuntimeError('Prepared stiffness inputs changed; discard the old plan')
                    paired=prepared
                    transaction_id=paired['transaction_id']
                self.gain_observation['candidates']=[dict(kp=r['kp'],kd=r['kd']) for r in paired['candidates']]
                record=dict(schema_version=12 if target_kd is not None else 7 if effort is None else 8,id=transaction_id,identity=self.identity(),
                    original_kd=list(self.b.raw.kd),kp=list(self.b.raw.kp),anchor=self._anchor(value),
                    requires_restore=True,created_unix=time.time(),gain_observation=copy.deepcopy(self.gain_observation),
                    paired_checkpoints=paired,motor_velocity_limit=.02,paired_limits=dict(LIMITS),effort_limits=limits,
                    physical_anchor=dict(motor_positions=value['motor_positions'],
                                         output_positions=value['state']['positions'],efforts=value['state']['efforts']))
                validate_paired_intent(record,checkpoint_set_validated=True)
                self.record=record
                # Planning may take longer than one feedback period; validate a
                # fresh hold and lease again before committing any intent.
                self._check_anchor(self._observe());self.c.control_lease.require()
                if self.c.control_lease.snapshot()['remaining_s'] < 1.5:
                    raise RuntimeError('Renew the lease after paired planning before committing the intent')
                try:self._persist(record)
                except Exception:
                    if self.path.exists():self.locked=True;self.status='recovery_required'
                    raise
                self.locked=True
                index=0
            else:
                if not self.locked or not self.paired or not self.record or self.record['id']!=resume_id:
                    raise RuntimeError('Explicit recovery requires this saved paired transaction')
                if (self.pairing_damping != (target_kd is not None)
                        or self.reducing_effort != (effort is not None)
                        or effort is not None and any(self.record['paired_checkpoints']['inputs'][k]!=v
                                                     for k,v in effort.items())):
                    raise RuntimeError('Recovery cannot change the saved operation or effort endpoint')
                evidence=self.record['gain_observation']
                if (list(target_kp)!=evidence['target_kp']
                        or target_kd is not None and target_kd!=evidence['target_kd'] or native_identity!=evidence['native_identity']
                        or duration_s!=evidence['duration_s'] or list(effort_limits)!=self.record['effort_limits']
                        or reference_frames is not None):
                    raise RuntimeError('Recovery cannot change the saved pairs, native identity or limits')
                self.gain_observation=copy.deepcopy(evidence)
                value=self._observe();self._check_anchor(value)
                index=value['gain_observation']['index']
                if max(map(abs,value['motor_velocity']+value['state']['velocities']))>.005:
                    raise RuntimeError('Paired recovery requires a stationary baseline')
                self.b.adopt_confirmed_pair(self.record['paired_checkpoints'],index)
            self.sequence_index=self.confirmed_index=index
            self.confirmed_kp=list(self.b.raw.kp);self.confirmed=list(self.b.raw.kd)
            self.target_kp=list(target_kp);self.target=list(self.gain_observation['target_kd'])
            self.sequence_end=0 if restore else len(self.gain_observation['candidates'])-1
            self.sequence_interval=duration_s/(len(self.gain_observation['candidates'])-1)
            self.duration=duration_s;self.restoring=restore
            self.started=self.last_advance=self.clock()
            self.pending_since=None;self.accepting=False;self.acceptance=None
            self.baseline_started=None;self.baseline_samples=0;self.baseline_tx=None
            self.active=True;self.status='observing_paired_baseline';self.error=None
            try:
                if resume_id is not None:self.b.configure_velocity_guard(None)
                self.b.configure_velocity_guard(.02);self.c._velocity_guard_event=None
                self.paired_generation=self.b.velocity_guard_status()['generation']
            except Exception as exc:self.stop(str(exc));raise
            self._invalidate_settings()
            return self.snapshot()
        finally:
            self._starting_paired=False
            if not self.locked:
                self.record=saved
                self.gain_observation=None if saved is None else saved.get('gain_observation')
                self.witness=None

    def restore(self,*args,**kwargs):
        if self.paired:raise RuntimeError('Use explicit paired recovery with its id; gains cannot be restored separately')
        return super().restore(*args,**kwargs)

    def accept(self,*args,**kwargs):
        if self.paired:
            self._check_anchor(self._observe())
            if self.reducing_effort or self.pairing_damping:self._check_effort_endpoint()
            self.b.flush_paired_checkpoint()
        return super().accept(*args,**kwargs)

    def _check_effort_endpoint(self):
        value=self._observe()
        paired=self.record['paired_checkpoints']
        endpoint=len(paired['candidates'])-1
        if (value['gain_observation']['index']!=endpoint
                or not self._acknowledged(value)
                or value['actuator']!=paired['candidates'][endpoint]['checkpoint']['actuator_target']):
            raise RuntimeError('Acceptance requires the confirmed final native pair')
        return dict(pair_index=endpoint,actuator=list(value['actuator']))

    def _acceptance_evidence(self):
        return self._check_effort_endpoint() if self.reducing_effort or self.pairing_damping else super()._acceptance_evidence()

    def _paired_output_guard(self,value,index):
        candidates=self.record['paired_checkpoints']['candidates']
        gravity=value['state']['extra']['driver']['gravity_torque']
        frames=[]
        for i in (self.sequence_index,index,0):
            row=candidates[i]
            frames.append(encode_supported_hold(row['kp'],row['kd'],row['checkpoint']['actuator_target'],gravity))
        changes=[];totals=[]
        for velocity in (value['motor_velocity'],[.02]*6,[-.02]*6):
            efforts=[equivalent_effort(f,value['motor_positions'],velocity) for f in frames]
            changes.extend(abs(a-b) for a,b in zip(efforts[1],efforts[0]))
            totals.extend(abs(a-b) for a,b in zip(efforts[1],efforts[2]))
        if self.reducing_effort and not self.restoring:
            axis=self.record['paired_checkpoints']['inputs']['joint']-1
            for velocity in (value['motor_velocity'],[0.]*6):
                before=equivalent_effort(frames[0],value['motor_positions'],velocity)[axis]
                after=equivalent_effort(frames[1],value['motor_positions'],velocity)[axis]
                if before*after<0 or abs(after)>abs(before)+1e-12:
                    raise RuntimeError('Live effort pair no longer reduces toward zero')
        self.guard_metrics=dict(max_step_equivalent_nm=max(changes),max_baseline_equivalent_nm=max(totals),
                                scope='same-feedback native protocol calculation; not contact force')
        if max(changes)>.01 or max(totals)>.1:
            raise RuntimeError('Paired publication exceeds live protocol effort bounds')

    def tick(self,now):
        if not self.paired:return super().tick(now)
        # The scheduler may have sampled its time before waiting for the API's
        # planning lock. Baseline and acceptance durations start after ownership.
        now=self.clock()
        if self.accepting:
            self._acceptance_tick(now)
            return True
        try:
            value=self._observe();self._check_anchor(value)
            if not self.active:
                # Stop never retries an ambiguous publication. Native timeout
                # holds its actual last pair until explicit recovery selects it.
                return True
            monitor=self.b.velocity_guard_status()
            if (not monitor['armed'] or monitor['limit_rad_s']!=.02 or monitor['event'] is not None
                    or monitor['generation']!=self.paired_generation):
                raise RuntimeError('Paired received-frame velocity monitoring changed or failed')
            if not monitor['ready']:
                if now-self.started>1:raise RuntimeError('Paired monitor readiness timed out')
                return True
            if not self._acknowledged(value):
                if self.pending_since is None or now-self.pending_since>.15:
                    raise RuntimeError('Native paired acknowledgement missing')
                return True
            self.confirmed_index=self.sequence_index
            self.confirmed_kp=list(self.b.raw.kp);self.confirmed=list(self.b.raw.kd);self.pending_since=None
            if self.status=='observing_paired_baseline':
                tx=value['state']['extra']['driver']['can_tx_frames']
                if type(tx) is not int or tx<0 or self.baseline_tx is not None and tx<self.baseline_tx:
                    raise RuntimeError('Paired native publication counter is invalid')
                if tx!=self.baseline_tx:
                    self.baseline_tx=tx;self.baseline_samples+=1
                    if self.baseline_started is None:self.baseline_started=now
                if now-self.started>3:raise RuntimeError('Paired baseline timed out')
                if self.baseline_started is None or now-self.baseline_started<1 or self.baseline_samples<50:return True
                record=dict(self.record,baseline_confirmation=dict(observed_s=now-self.baseline_started,samples=self.baseline_samples))
                self._persist(record);self.record=record
                self.started=self.last_advance=now;self.status='ramping'
                return True
            if now-self.started>3*self.duration+2:raise RuntimeError('Paired transition deadline exceeded')
            if self.sequence_index==self.sequence_end:
                self.b.flush_paired_checkpoint()
                if self.restoring:self._finish_restore()
                else:
                    completed=dict(restoring=False,kp=list(self.b.raw.kp),kd=list(self.b.raw.kd),completed_unix=time.time())
                    if self.reducing_effort or self.pairing_damping:completed.update(self._check_effort_endpoint())
                    record=dict(self.record,completed_transition=completed)
                    self._persist(record);self.record=record;self.active=False;self.status='held_requires_restore'
                return True
            if now-self.last_advance<self.sequence_interval:return True
            index=self.sequence_index+(1 if self.sequence_end>self.sequence_index else -1)
            self._paired_output_guard(value,index)
            self.pending_since=now;self.pending_tx=value['state']['extra']['driver']['can_tx_frames']
            self.sequence_index=index;self.last_advance=now
            self.b.command_paired_hold(self.record['paired_checkpoints']['candidates'][index],
                                       damping=self.pairing_damping)
            return True
        except Exception as exc:
            self.stop(str(exc));raise
