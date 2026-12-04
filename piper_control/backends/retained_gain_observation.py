"""Read-only recognition of a stationary native output among declared commands.

This does not reconstruct arbitrary requested gains: automatic damping, saturation,
Cartesian gains, moving feedback and commands outside the declared set are rejected.
It neither constructs a backend nor enables a fallback in HardwareBackend. A caller
must separately establish command ownership, executable identity and a durable set
of possible commands before using any result for reconnect continuity.
"""
from __future__ import annotations

import copy
import math
from pathlib import Path

from .hold_gain_preflight import _six


def validate_native_identity(identity):
    if (not isinstance(identity,dict)
            or set(identity) != {'pid','start_ticks','uid','executable_sha256'}
            or any(type(identity[k]) is not int or identity[k] < 0 for k in ('pid','start_ticks','uid'))
            or identity['pid'] <= 1 or identity['start_ticks'] <= 0
            or not isinstance(identity['executable_sha256'],str)
            or len(identity['executable_sha256']) != 64
            or any(c not in '0123456789abcdef' for c in identity['executable_sha256'])):
        raise ValueError('A complete explicit native process identity is required')


class NativeGainWitness:
    """Pin a separately qualified writer without signalling or pausing it."""
    def __init__(self,identity):
        from .driver_pause import process_identity
        validate_native_identity(identity)
        if process_identity(identity['pid']) != identity:
            raise RuntimeError('Native writer identity does not match the prepared evidence')
        self.identity=dict(identity)
        self.root=Path('/proc')/str(identity['pid'])
        st=(self.root/'exe').stat()
        self.executable=(st.st_dev,st.st_ino)
        self.check()

    def check(self):
        from .driver_pause import _stat
        try:
            status,birth=_stat(self.identity['pid'])
            st=(self.root/'exe').stat()
            uid=self.root.stat().st_uid
        except OSError as exc:
            raise RuntimeError('Qualified native writer is no longer observable') from exc
        if (status not in ('R','S') or birth != self.identity['start_ticks']
                or uid != self.identity['uid']
                or (st.st_dev,st.st_ino) != self.executable):
            raise RuntimeError('Qualified native writer exited, paused or changed identity')


class StaticGainMatcher:
    """Accumulate distinct native samples; never publish or sleep inside a ROS lock."""
    def __init__(self,candidates):
        self.candidates=candidates
        self.samples=[]

    def feed(self,stamp,state):
        sample=dict(received_monotonic=stamp,state=copy.deepcopy(state))
        now,signature,tx=_validate_static_sample(sample)
        # Reject unknown or ambiguous commands immediately, before accumulating.
        identify_retained_gains(state['extra']['driver'],state['positions'],self.candidates)
        if self.samples:
            old_time,old_signature,old_tx=_validate_static_sample(self.samples[-1])
            if now == old_time:return None
            if now < old_time:raise ValueError('Native observation time moved backwards')
            if signature != old_signature or now-old_time > .05 or tx <= old_tx:
                self.samples=[]
        self.samples.append(sample)
        if len(self.samples)>101:raise ValueError('Excessive native observation rate')
        if len(self.samples)>=6 and now-self.samples[0]['received_monotonic']>=.1:
            return confirm_static_window(self.samples,self.candidates)
        return None


def damping_candidates(kp, original_kd, target_kd, duration_s=4., period_s=.02):
    """Finite, precomputable positive-Kd sequence, including both exact endpoints."""
    kp, original, target = map(_six,(kp,original_kd,target_kd))
    if (type(duration_s) not in (int,float) or not math.isfinite(duration_s)
            or not 2 <= duration_s <= 20 or period_s != .02
            or any(not 0 < k < 500 for k in kp)
            or any(not .0001 <= k < 100 for k in original+target)
            or max(abs(a-b) for a,b in zip(original,target)) > 1
            or max(abs(a-b) for a,b in zip(original,target))/duration_s > .2):
        raise ValueError('Invalid bounded stationary damping sequence')
    if original == target:
        raise ValueError('A damping sequence must change at least one joint')
    steps = math.ceil(duration_s/period_s)
    values = [list(original)] + [[a+(b-a)*i/steps for a,b in zip(original,target)]
                               for i in range(1,steps)] + [list(target)]
    # Recognition must be unambiguous at the native JSON floating point precision.
    if max(abs(a-b) for a,b in zip(original,target))/steps <= 1e-5:
        raise ValueError('Damping candidates too close for independent recognition')
    return [dict(kp=list(kp),kd=kd) for kd in values]


def stiffness_candidates(original_kp, kd, target_kp, duration_s=4., period_s=.02):
    """Finite small positive stiffness increase; damping is held constant."""
    original, kd, target = map(_six, (original_kp, kd, target_kp))
    if (type(duration_s) not in (int,float) or not math.isfinite(duration_s)
            or not 2 <= duration_s <= 20 or period_s != .02
            or any(not 0 < k < 500 for k in original+target)
            or any(not .0001 <= k < 100 for k in kd)
            or any(not 0 <= b-a <= min(1.5, .5*a) for a,b in zip(original,target))
            or max(abs(a-b) for a,b in zip(original,target))/duration_s > .5):
        raise ValueError('Stiffness increase requires <=1.5 per axis, <=50 percent and <=0.5 per second')
    steps = math.ceil(duration_s/period_s)
    if max(abs(a-b) for a,b in zip(original,target))/steps <= 1e-5:
        raise ValueError('Stiffness candidates too close for independent recognition')
    values = [list(original)] + [[a+(b-a)*i/steps for a,b in zip(original,target)]
                               for i in range(1,steps)] + [list(target)]
    return [dict(kp=kp,kd=list(kd)) for kp in values]


def stiffness_reduction_candidates(original_kp, kd, target_kp, duration_s=4., period_s=.02):
    """Separate finite one-axis reduction: preserve at least 90% of stiffness.

    The increase-only contract above is unchanged. This sequence requires its
    own durable schema so old records cannot silently acquire new semantics.
    Native wire-output and received-frame guards still apply to every step.
    """
    original, kd, target = map(_six, (original_kp, kd, target_kp))
    if (type(duration_s) not in (int,float) or not math.isfinite(duration_s)
            or not 2 <= duration_s <= 20 or period_s != .02
            or any(not 0 < k < 500 for k in original+target)
            or any(not .0001 <= k < 100 for k in kd)
            or sum(a != b for a,b in zip(original,target)) != 1
            or any(not 0 <= a-b <= min(1.5, .1*a) for a,b in zip(original,target))
            or max(abs(a-b) for a,b in zip(original,target))/duration_s > .5):
        raise ValueError('One-axis stiffness reduction requires <=1.5, <=10 percent and <=0.5 per second')
    steps = math.ceil(duration_s/period_s)
    if max(abs(a-b) for a,b in zip(original,target))/steps <= 1e-5:
        raise ValueError('Stiffness candidates too close for independent recognition')
    values = [list(original)] + [[a+(b-a)*i/steps for a,b in zip(original,target)]
                               for i in range(1,steps)] + [list(target)]
    return [dict(kp=kp,kd=list(kd)) for kp in values]


def identify_retained_gains(driver, output_positions, candidates):
    """Match one declared command to actual native adaptive-gain feedback.

    Positions must be the unchanged native output-joint sample, not motor positions,
    a target, a reconstructed zero-band estimate or a filtered measurement. The
    caller supplies a coherent sample; confirm_static_window checks a stronger
    stationary observation window. No inference is made from encoded CAN gains.
    """
    from piper_x_driver import _core
    q, target = _six(output_positions),_six(driver['mit_target'])
    if (driver['mode'] != 'mit' or not driver['mit_ready']
            or not driver['position_hold_on_timeout'] or driver.get('read_only')
            or driver.get('cartesian_mit_active') or driver.get('last_error')
            or any(_six(driver['mit_target_velocity'])) or any(_six(driver['mit_target_torque']))):
        raise ValueError('Recognition requires an ordinary persistent static MIT hold')
    kp_applied,kd_applied = _six(driver['applied_kp']),_six(driver['applied_kd'])
    if (any(not 0 < k < 500-1e-7 for k in kp_applied)
            or any(not 0 < k < 100-1e-7 for k in kd_applied)):
        raise ValueError('Saturated or nonpositive native gains are ambiguous')
    config = driver['configuration']
    amount,b,power = driver['s_a_applied'],config['adaptive_stiffness_b'],config['adaptive_stiffness_power']
    if (any(type(v) not in (int,float) or not math.isfinite(v) for v in (amount,b,power))
            or not 0 <= amount <= 5 or not 0 < b <= 10 or not 0 < power <= 20):
        raise ValueError('Invalid native adaptive-gain parameters')
    multipliers = [_core.adaptive_stiffness_scale(t-p,amount,b,power) for t,p in zip(target,q)]
    if not isinstance(candidates,list) or not 1 <= len(candidates) <= 1001:
        raise ValueError('A finite declared command set is required')
    matches=[]
    for index,candidate in enumerate(candidates):
        kp,kd = _six(candidate['kp']),_six(candidate['kd'])
        if any(not 0 < k < 500 for k in kp) or any(not .0001 <= k < 100 for k in kd):
            raise ValueError('Only explicit positive gain candidates are identifiable')
        predicted_kp=[min(500.,k*m) for k,m in zip(kp,multipliers)]
        predicted_kd=[min(100.,d*math.sqrt(p/k)) for d,p,k in zip(kd,predicted_kp,kp)]
        kp_error=max(abs(a-b) for a,b in zip(kp_applied,predicted_kp))
        kd_error=max(abs(a-b) for a,b in zip(kd_applied,predicted_kd))
        if kp_error <= 1e-7 and kd_error <= 1e-7:
            # Native target fields, when available, are additional independent evidence.
            if 'mit_target_kp' in driver or 'mit_target_kd' in driver:
                if (max(abs(a-b) for a,b in zip(_six(driver['mit_target_kp']),kp)) > 1e-8
                        or max(abs(a-b) for a,b in zip(_six(driver['mit_target_kd']),kd)) > 1e-8):
                    raise ValueError('Retained native request disagrees with computed gain evidence')
            matches.append(dict(index=index,kp=list(kp),kd=list(kd),
                                maximum_kp_residual=kp_error,maximum_kd_residual=kd_error))
    if len(matches) != 1:
        raise ValueError('Native gains must match exactly one declared positive command')
    return dict(matches[0],source='declared_command_native_gain_match',
                scope='Native output calculation only; not motor acknowledgement or motion accuracy')


def _validate_static_sample(sample):
    now=sample['received_monotonic'];state=sample['state'];driver=state['extra']['driver']
    if (type(now) not in (int,float) or not math.isfinite(now)
            or not state['enabled'] or not state['connected'] or not state['command_ready']
            or state['errors'] or not 0 <= state['feedback_age'] <= .05
            or not 0 <= state['extra']['driver_age'] <= .05
            or max(map(abs,_six(state['velocities']))) > .005
            or state['extra'].get('feedback_reconstruction')):
        raise ValueError('Fresh unmodified stationary output feedback required')
    confirmation=driver['can_tx_confirmation']
    if not confirmation['supported'] or confirmation['failed']:
        raise ValueError('Native CAN output health unavailable')
    signature=(list(_six(state['positions'])),driver['mit_target'],driver['applied_kp'],
               driver['applied_kd'],driver['configuration'],driver['s_a_applied'])
    tx=driver['can_tx_frames']
    if type(tx) is not int or tx < 0:
        raise ValueError('Invalid native publication counter')
    return now,signature,tx


def confirm_static_window(samples,candidates):
    """Require >=100ms of distinct, fresh, identical native hold observations.

    Pure verification of supplied records. It does not assert that a saved window
    is still current, or authorize publication based on a historical result.
    """
    if len(samples) < 6:
        raise ValueError('At least six distinct static observations required')
    first,previous,answer = None,None,None
    for sample in samples:
        now,signature,tx = _validate_static_sample(sample)
        state = sample['state'];driver = state['extra']['driver']
        if previous is not None:
            if not 0 < now-previous[0] <= .05 or tx <= previous[1] or signature != first:
                raise ValueError('Static window changed, repeated or exceeded the observation gap')
        else:first=signature
        current=identify_retained_gains(driver,state['positions'],candidates)
        if answer is not None and current['index'] != answer['index']:
            raise ValueError('Inconsistent recognized command')
        answer=current;previous=(now,tx)
    duration=samples[-1]['received_monotonic']-samples[0]['received_monotonic']
    if duration < .1:
        raise ValueError('Static observation window must span at least 100ms')
    return dict(answer,duration_s=duration,observations=len(samples),hardware_commands_sent=False)
