"""Finite single-code effort probe at a frozen target, never enabled at startup.

Unlike retained gain trials, this probe never changes gains, targets or observer
state. Stop withdraws its bounded additive effort; the native 0.2 s watchdog also
withdraws it on loss of this publisher. A fresh zero-effort acknowledgement is
required before ordinary control resumes. This is not physical stop verification.
"""
from __future__ import annotations

import copy
import math
import time
import uuid

from .backends.hold_gain_preflight import _six
from .backends.retained_gain_observation import NativeGainWitness


def near(a, b, tol=1e-8):
    return max(abs(x-y) for x,y in zip(_six(a),_six(b))) <= tol


class HoldingProbe:
    speed_limit = .02
    displacement_limit = .003
    acknowledgement_timeout = .15

    def __init__(self, controller):
        self.c, self.b = controller, controller.backend
        self.clock = time.monotonic
        self.locked = False
        self.record = None
        self.witness = None

    def require_clear(self):
        if self.locked:
            raise RuntimeError('Transient hold probe must finish withdrawal before ordinary control')

    def snapshot(self):
        return dict(available=True,active=self.locked,
                    **copy.deepcopy(self.record or dict(status='inactive')))

    def _anchor(self, obs):
        d = obs['state']['extra']['driver']
        return dict(nominal=obs['nominal'],actuator=obs['actuator'],offset=obs['offset'],bias=obs['bias'],
                    kp=list(self.b.raw.kp),kd=list(self.b.raw.kd),hold_kd=obs['hold_kd'],
                    configuration=copy.deepcopy(d['configuration']),frames=self.c.frames(),
                    scales=[d[k] for k in ('gravity_scale_applied','friction_scale_applied','s_a_applied')])

    def _observe(self, *, require_envelope=True):
        from piper_x_driver import _core
        self.witness.check()
        obs = self.b.frozen_hold_observation(timeout=.03)
        s, d = obs['state'],obs['state']['extra']['driver']
        if (not s['enabled'] or not s['connected'] or not s['command_ready'] or s['errors']
                or not 0 <= s['feedback_age'] <= .03 or not 0 <= s['extra']['driver_age'] <= .05
                or s['extra'].get('driver_last_error') or d.get('last_error')
                or d['mode'] != 'mit' or not d['mit_ready'] or not d['position_hold_on_timeout']
                or d.get('read_only') or d.get('cartesian_mit_active')):
            raise RuntimeError('Fresh ordinary native MIT hold required for transient probe')
        for field in ('positions','velocities','efforts'):_six(s[field])
        for field in ('motor_positions','motor_velocity','nominal','actuator','offset','bias'):_six(obs[field])
        if (not near(obs['actuator'],d['mit_target']) or not near(obs['nominal'],self.c._q.tolist())
                or not near(obs['hold_kd'],self.b.raw.kd) or any(_six(d['mit_target_velocity']))
                or any(_six(d['friction_torque'])) or d['friction_scale_applied'] != 0):
            raise RuntimeError('Frozen hold ownership or compensation changed')
        tx=d['can_tx_confirmation']
        if not tx['supported'] or tx['failed']:
            raise RuntimeError('Native CAN confirmation unavailable or failed')
        # A distinct verifier for this explicit transient command, not the static
        # gain matcher (which must continue to reject all nonzero torque).
        cfg=d['configuration'];amount=d['s_a_applied']
        b,power=cfg['adaptive_stiffness_b'],cfg['adaptive_stiffness_power']
        if any(not math.isfinite(x) for x in (amount,b,power)) or not 0<=amount<=5 or not 0<b<=10 or not 0<power<=20:
            raise RuntimeError('Invalid native gain configuration')
        kp,kd=_six(self.b.raw.kp),_six(self.b.raw.kd)
        if any(not 0<x<500 for x in kp) or any(not 0<x<100 for x in kd):
            raise RuntimeError('Positive explicit gains required')
        predicted=[min(500.,k*_core.adaptive_stiffness_scale(t-q,amount,b,power))
                   for k,t,q in zip(kp,d['mit_target'],s['positions'])]
        damping=[min(100.,k*math.sqrt(p/base)) for k,p,base in zip(kd,predicted,kp)]
        if (any(p>=500-1e-7 for p in predicted) or not near(d['applied_kp'],predicted,1e-7)
                or not near(d['applied_kd'],damping,1e-7)):
            raise RuntimeError('Native fixed gain evidence changed')
        if any(round(p*4095/(500*scale))<=0 or d<10*scale/4095
               for p,d,scale in zip(predicted,damping,_core.MIT_GAIN_SCALE)):
            raise RuntimeError('All native impedances must remain positively quantized')
        for name,want in (('mit_target_kp',kp),('mit_target_kd',kd)):
            if name in d and not near(d[name],want):raise RuntimeError('Native logical gains changed')
        allowed=[self.zero] if self.record is None else [self.requested]
        if self.pending_since is not None:allowed.append(self.previous)
        if self.record is not None and self.record['status']=='withdrawing':allowed.append(self.zero)
        for key in ('mit_target_torque','output_torque'):
            if not any(near(d[key],candidate) for candidate in allowed):
                raise RuntimeError('Unexpected native additive or residual effort')
        if self.record is not None:
            if self._anchor(obs) != self.record['anchor']:
                raise RuntimeError('Probe target, gains, frames or observers changed')
            if require_envelope:
                if (not near(s['positions'],self.measured_anchor,self.displacement_limit)
                        or not near(obs['motor_positions'],self.motor_anchor,self.displacement_limit)):
                    raise RuntimeError('Probe displacement exceeded 0.003 rad')
                if not near(s['efforts'],self.effort_anchor,.3):
                    raise RuntimeError('Probe measured effort change exceeded 0.3 Nm')
                if max(map(abs,obs['motor_velocity']+s['velocities'])) > self.speed_limit:
                    raise RuntimeError('Probe velocity exceeds 0.02 rad/s')
        return obs

    def start(self, joint, direction, baseline_s, pulse_s, recovery_s, native_identity):
        from piper_x_driver import _core
        self.require_clear()
        if type(joint) is not int or not 1<=joint<=6 or type(direction) is not int or direction not in (-1,1):
            raise ValueError('Probe requires one joint and a direction of -1 or +1')
        for value,lower,upper in ((baseline_s,5,30),(pulse_s,1,20),(recovery_s,3,30)):
            if type(value) not in (int,float) or not math.isfinite(value) or not lower<=value<=upper:
                raise ValueError('Invalid finite probe duration')
        if not self.b.velocity_guard_available or self.b.velocity_guard_status()['armed']:
            raise RuntimeError('An available, initially disabled motor guard is required')
        witness=NativeGainWitness(native_identity)
        self.witness=witness
        self.zero=[0.]*6;self.requested=self.zero[:];self.previous=self.zero[:]
        self.pending_since=None
        old_record=self.record;self.record=None
        try:obs=self._observe()
        except Exception:
            self.record=old_record
            raise
        if max(map(abs,obs['motor_velocity']+obs['state']['velocities'])) > self.speed_limit:
            self.record=old_record
            raise RuntimeError('Probe requires motor velocity within 0.02 rad/s')
        pulse=self.zero[:];pulse[joint-1]=direction*32*_core.JOINT_TORQUE_C[joint-1]/4095
        if abs(pulse[joint-1]) > .01:raise ValueError('One native torque code exceeds step bound')
        now=self.clock()
        record=dict(id=uuid.uuid4().hex,status='baseline',error=None,withdrawal_confirmed=False,
                    native_identity=copy.deepcopy(native_identity),anchor=self._anchor(obs),
                    joint=joint,direction=direction,additive_torque=pulse,baseline_s=baseline_s,
                    pulse_s=pulse_s,recovery_s=recovery_s,started_monotonic=now,
                    transitions=[dict(status='baseline',monotonic=now)],
                    prior_guard=self.b.velocity_guard_status(),guard=None,
                    physical_precision_accepted=False,
                    scope='Finite additive command probe; completion is not physical precision acceptance')
        self.b.configure_velocity_guard(self.speed_limit)
        self.record=record;self.locked=True
        self.measured_anchor=list(obs['state']['positions']);self.motor_anchor=obs['motor_positions'][:]
        self.effort_anchor=list(obs['state']['efforts'])
        self.last_tick=self.phase_started=now
        self.pending_tx=None;self.pulse_confirmed=False
        return self.snapshot()

    def _phase(self, status, now):
        self.record['status']=status;self.phase_started=now
        self.record['transitions'].append(dict(status=status,monotonic=now))

    def stop(self, reason='external stop'):
        if not self.locked:return
        if self.record['error'] is None:self.record['error']=str(reason)
        if self.record['status']!='withdrawing':self._phase('withdrawing',self.clock())

    def prepare_close(self):
        if not self.locked:return
        self.stop('API closing')
        state=self.b.raw.read()
        if not state['enabled']:
            self.b.raw.require_disabled_tuning()
            return
        # A foreign target or unobservable writer must not be overwritten by
        # normal backend shutdown. Keep the controller alive for observation.
        obs=self._observe(require_envelope=False)
        self._publish(self.zero,self.clock(),obs)

    def _publish(self, torque, now, obs):
        if torque != self.requested:
            self.previous=self.requested[:];self.requested=torque[:]
            self.pending_since=now
            self.pending_tx=obs['state']['extra']['driver']['can_tx_frames']
        self.b.command_hold_probe(torque)

    def _confirmed(self, obs):
        d=obs['state']['extra']['driver']
        return (near(d['mit_target_torque'],self.requested) and near(d['output_torque'],self.requested)
                and d['can_tx_confirmation'].get('pending') == 0
                and (self.pending_tx is None or d['can_tx_frames']>=self.pending_tx+6))

    def _finish(self, now, *, disabled=False):
        failed=self.record['error'] is not None
        self.record['guard']=self.b.velocity_guard_status()
        self.record['withdrawal_confirmed']=not disabled
        self.record['disabled_confirmed']=disabled
        self.record['finished_monotonic']=now
        self._phase('aborted' if failed else 'completed',now)
        self.locked=False
        # On failure retain the armed monitor and its event for explicit clearing.
        if not failed:self.b.configure_velocity_guard(None)

    def tick(self, now):
        if not self.locked:return
        phase=self.record['status']
        if not math.isfinite(now) or not 0<=now-self.last_tick<=.03:
            self.stop('Probe scheduler discontinuity')
        self.last_tick=now
        if not self.c.control_lease.snapshot()['active']:
            self.stop('Probe control lease expired or was stopped')
        guard=self.b.velocity_guard_status();self.record['guard']=guard
        if guard['event'] is not None:self.stop('Motor velocity guard: '+guard['event']['reason'])
        try:
            state=self.b.raw.read()
            if not state['enabled']:
                # This checks all six valid disabled flags, not merely the
                # aggregate enabled=False value (which can mean partial loss).
                self.b.raw.require_disabled_tuning()
                self.stop('Motors confirmed disabled during probe')
                self._finish(now,disabled=True)
                return
            obs=self._observe(require_envelope=self.record['status']!='withdrawing')
            phase=self.record['status']
            if self.pending_since is not None:
                if self._confirmed(obs):
                    self.pending_since=None;self.previous=self.requested[:]
                    if any(self.requested):self.pulse_confirmed=True
                elif now-self.pending_since>self.acknowledgement_timeout and phase!='withdrawing':
                    raise RuntimeError('Native probe acknowledgement timed out')
            if phase=='baseline' and now-self.phase_started>=self.record['baseline_s']:
                if not guard['ready'] or not self._confirmed(obs):
                    raise RuntimeError('No complete guarded and acknowledged baseline')
                self._phase('pulse',now);phase='pulse'
            if phase=='pulse' and now-self.phase_started>=self.record['pulse_s']:
                if not self.pulse_confirmed:raise RuntimeError('Pulse was never acknowledged')
                self._phase('withdrawing',now);phase='withdrawing'
            if phase=='withdrawing':
                # Do not claim completion from a timer; observe a later native
                # zero-effort output before allowing any other operation.
                was_zero=not any(self.requested) and self.pending_since is None and self._confirmed(obs)
                self._publish(self.zero,now,obs)
                if was_zero:
                    if self.record['error'] is not None:self._finish(now)
                    else:self._phase('recovery',now)
            elif phase=='recovery':
                self._publish(self.zero,now,obs)
                if now-self.phase_started>=self.record['recovery_s']:self._finish(now)
            else:self._publish(self.record['additive_torque'] if phase=='pulse' else self.zero,now,obs)
        except Exception as exc:
            self.stop(str(exc))
            # Faults never refresh a nonzero command. If the frozen ownership
            # witness is still valid, request zero; otherwise rely on the native
            # watchdog and wait for fresh evidence rather than overwrite targets.
            try:
                obs=self._observe(require_envelope=False)
                self._publish(self.zero,now,obs)
            except Exception as cleanup:
                self.record['withdrawal_wait_reason']=str(cleanup)
