"""Exclusive calibration jobs using the common controller and vendor fitters.

No additional ROS motion publisher, firmware mode change or gain replacement is
needed for arm probes. Measured joint torque is the identification source, so
the existing compensation can continue supporting the arm during collection.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import threading
import time
import uuid

import numpy as np
import yaml

from .planning import Plan


def vendor_modules():
    root = Path(__file__).parents[1] / 'vendor/Piper_workspace/src'
    for package in ('piper_x_driver','piper_gravity','piper_friction'):
        path = str(root/package)
        if (root/package/package).is_dir() and path not in sys.path:
            sys.path.append(path)
    try:
        from piper_gravity import identification as gravity
        from piper_friction import identification as friction
        from piper_x_driver import gravity as gravity_model, friction as friction_model
    except ImportError as exc:
        raise RuntimeError('Vendor calibration modules unavailable; source scripts/env.sh or install the reference workspace') from exc
    return gravity,friction,gravity_model,friction_model


def sweep_plan(start, axis, end, speed, planner):
    """Constant-speed middle with cosine velocity ramps and zero endpoint speed."""
    distance = abs(end-start[axis])
    ramp = min(.4,distance/(2*speed))
    cruise = distance/speed-ramp
    sign = 1 if end>start[axis] else -1
    times = np.r_[np.linspace(0,ramp,17),ramp+cruise,
                  ramp+cruise+np.linspace(0,ramp,17)[1:]]
    positions,velocities = [],[]
    for t in times:
        if t<=ramp:
            x=speed*(t/2-ramp/(2*math.pi)*math.sin(math.pi*t/ramp))
            v=speed*(1-math.cos(math.pi*t/ramp))/2
        elif t<=ramp+cruise:
            x=speed*(t-ramp/2);v=speed
        else:
            u=t-ramp-cruise
            x=speed*(cruise+ramp/2+u/2+ramp/(2*math.pi)*math.sin(math.pi*u/ramp))
            v=speed*(1+math.cos(math.pi*u/ramp))/2
        q=start.copy();q[axis]+=sign*x
        dq=np.zeros(6);dq[axis]=sign*v
        positions.append(q);velocities.append(dq)
    return planner.validate(Plan(times,np.asarray(positions),np.asarray(velocities)))


class CalibrationJob:
    def __init__(self, controller, kind, joint=2, q_min=None, q_max=None, num_points=7,
                 speeds=(.03,.06,.12), settle_time=1., approach_speed=.05, **confirmations):
        self.c = controller
        self.id = uuid.uuid4().hex
        self.kind,self.joint = kind,joint
        self.active=True
        self.status='collecting'
        self.phase='preparing'
        self.error=None
        self.result=None
        self.samples=[]
        self.index=0
        self.segment_start=None
        self.last_sample=-math.inf
        self.elapsed=0.
        self.progress_elapsed=0.
        self.created=time.time()
        self._thread=None
        self._cancelled=threading.Event()
        from .hold_guardian import state_directory
        self.directory=state_directory()/'calibration'/self.id
        self.directory.mkdir(parents=True,exist_ok=False)
        self.modules=vendor_modules()
        self.raw=getattr(controller.backend,'raw',controller.backend)
        self.source=None
        self.source_hash=None
        self.model=None
        self.segments=[]
        self.duration=0.
        self.initial=controller._command_start(controller.backend.read())
        self.initial_measured=np.asarray(controller.backend.read()['positions'])
        self.config=dict(joint=joint,q_min=q_min,q_max=q_max,num_points=num_points,
                         speeds=list(speeds),settle_time=settle_time,approach_speed=approach_speed)
        if kind=='gripper_zero':
            if not confirmations.get('confirm_supported') or not confirmations.get('confirm_closed_unloaded'):
                raise ValueError('Gripper zero requires an unloaded, physically closed gripper and a reliably supported arm')
            if controller.backend.read()['enabled']:
                raise RuntimeError('Gripper zero requires disabled motors; it will not disable an unsupported arm automatically')
            if not controller.backend.read().get('gripper',{}).get('available'):
                raise RuntimeError('This robot has no gripper')
            return
        if kind not in ('gravity','friction'):
            raise ValueError('Calibration kind must be gravity, friction or gripper_zero')
        if type(joint) is not int or joint not in range(1,7):raise ValueError('Joint must be 1..6')
        if not all(type(v) in (float,int) and math.isfinite(v) for v in (q_min,q_max,settle_time,approach_speed)):
            raise ValueError('Calibration range and timing must be finite')
        if not .02<=q_max-q_min<=1.5 or not .2<=settle_time<=5 or not .005<=approach_speed<=.2:
            raise ValueError('Range must span 0.02..1.5 rad; settle 0.2..5 s; approach 0.005..0.2 rad/s')
        if type(num_points) is not int or not 3<=num_points<=31:
            raise ValueError('Gravity probe requires 3..31 points')
        if not 2<=len(speeds)<=8 or not all(type(v) in (int,float) and math.isfinite(v) and .01<=v<=.5 for v in speeds):
            raise ValueError('Friction probe requires 2..8 speeds within 0.01..0.5 rad/s')
        axis=joint-1
        pre_travel=min(.02,(q_max-q_min)/4) if kind=='gravity' else 0
        for angle in (q_min-pre_travel,q_max+pre_travel):
            q=self.initial.copy();q[axis]=angle;controller.planner.joints(q)
        if max(abs(q_min-self.initial[axis]),abs(q_max-self.initial[axis]))>1.:
            raise ValueError('Calibration range must be within 1 rad of the current joint target')
        data=controller.backend.read()
        if len(data.get('efforts',[]))!=6 or not np.isfinite(data['efforts']).all():
            raise RuntimeError('Measured six-axis torque feedback is required')
        gm,fm=self.modules[2:]
        arm_id=getattr(self.raw,'arm_id','simulation')
        config=getattr(self.raw,'config',{})
        path=getattr(self.raw,'config_path',None)
        key=kind+'_config'
        if path and config.get(key):
            self.source=(Path(path).parent/config[key]).resolve()
            self.source_hash=hashlib.sha256(self.source.read_bytes()).hexdigest()
        gravity_path=(Path(path).parent/config['gravity_config']).resolve() if path and config.get('gravity_config') else None
        gravity=gm.load_gravity_model(gravity_path) if gravity_path else gm.ArmGravityModel(arm_id=arm_id)
        gravity=gravity.for_effector(controller.model.end_effector)
        self.gravity=gravity
        self.cad=gm.ArmGravityModel(arm_id=arm_id,effector_model=gravity.effector_model,added_mass_kg=gravity.added_mass_kg)
        self.model=(gm.load_gravity_model(self.source).for_effector(controller.model.end_effector) if self.source else gravity) if kind=='gravity' else (
            fm.load_friction_model(self.source) if self.source else fm.ArmFrictionModel(arm_id=arm_id))
        current=self.initial.copy()
        def move(angle, phase='approach', direction=0, speed=None):
            nonlocal current
            target=current.copy();target[axis]=angle
            if abs(angle-current[axis])<1e-9:return
            if phase=='sweep':
                plan=sweep_plan(current,axis,angle,speed,controller.planner)
            else:
                duration=max(.1,1.875*abs(angle-current[axis])/min(approach_speed,controller.planner.velocity[axis]))
                plan=controller.planner.movej(current,target,duration)
            self.segments.append(dict(phase=phase,direction=direction,plan=plan,duration=plan.duration,speed=speed))
            current=target
        def hold(phase='settle',direction=0):
            self.segments.append(dict(phase=phase,direction=direction,plan=None,q=current.copy(),duration=settle_time,speed=None))
        if kind=='gravity':
            points=np.linspace(q_min,q_max,num_points)
            move(q_min-pre_travel);hold()
            for direction,waypoints in ((1,points),(-1,points[::-1])):
                if direction<0:move(q_max+pre_travel);hold()
                for angle in waypoints:move(angle);hold('measure',direction)
        else:
            move(q_min)
            for speed in speeds:
                hold();move(q_max,'sweep',1,speed)
                hold();move(q_min,'sweep',-1,speed)
        move(self.initial[axis],'return');hold('final_hold')
        self.duration=sum(s['duration'] for s in self.segments)
        if self.duration>900:raise ValueError('Calibration exceeds the 15 minute job limit')

    def snapshot(self):
        return dict(id=self.id,kind=self.kind,joint=self.joint,active=self.active,status=self.status,phase=self.phase,
                    progress=min(1.,self.progress_elapsed/max(.001,self.duration)),duration=self.duration,
                    samples=len(self.samples),error=self.error,result=copy.deepcopy(self.result),config=self.config,
                    source='simulation' if self.c.backend.name=='simulation' else 'hardware measured joint torque',
                    files=[p.name for p in self.directory.iterdir() if p.is_file()])

    def cancel(self, error=None):
        self._cancelled.set()
        self.active=False
        self.status='failed' if error else 'cancelled'
        self.error=error
        self.c._operation=None
        self.c._tracking(False)
        self.c._mode='idle' if self.c.backend.read()['enabled'] else 'disabled'
        self._persist()

    def _persist(self):
        try:
            if self.kind=='gravity':self.modules[0].save_probe_samples_csv(self.samples,self.directory/'samples.csv')
            elif self.kind=='friction':self.modules[1].save_samples_csv(self.samples,self.directory/'samples.csv')
            (self.directory/'report.json').write_text(json.dumps(self.snapshot(),indent=2,allow_nan=False)+'\n')
        except OSError as exc:
            self.error=(self.error or '')+'; cannot save result: '+str(exc)

    def tick(self, now, data):
        if self.kind=='gripper_zero':return self.c._q,np.zeros(6)
        if self.segment_start is None:self.segment_start=now
        if self.status=='fitting':return self.c._q,np.zeros(6)
        q=np.asarray(data['positions']);dq=np.asarray(data.get('velocities',[]))
        effort=np.asarray(data.get('efforts',[]))
        if any(v.shape!=(6,) or not np.isfinite(v).all() for v in (q,dq,effort)):
            raise RuntimeError('Calibration stopped: six finite positions, velocities and torques are required')
        if np.max(np.abs(dq))>1.2:
            raise RuntimeError('Calibration stopped: velocity feedback invalid or above 1.2 rad/s')
        if np.max(np.abs(q-self.c._q))>.15:
            raise RuntimeError('Calibration stopped: following error exceeds 0.15 rad')
        elapsed=now-self.segment_start
        segment=self.segments[self.index]
        if elapsed>=segment['duration']:
            self.elapsed+=segment['duration']
            self.index+=1
            self.segment_start=now
            if self.index>=len(self.segments):
                self.status='fitting';self.phase='fitting'
                self.c._tracking(False)
                self._thread=threading.Thread(target=self._fit,name='calibration-fit',daemon=True)
                self._thread.start()
                return self.initial.copy(),np.zeros(6)
            segment=self.segments[self.index];elapsed=0.
        self.phase=segment['phase']
        self.progress_elapsed=self.elapsed+elapsed
        target,velocity=(segment['plan'].sample(elapsed) if segment['plan'] else (segment['q'],np.zeros(6)))
        self.c._tracking(bool(np.any(velocity)))
        axis=self.joint-1
        measure=(self.phase=='measure' and elapsed>=segment['duration']*.5 and abs(dq[axis])<.03)
        sweep=(self.phase=='sweep' and abs(abs(velocity[axis])-segment['speed'])<1e-5)
        if (measure or sweep) and now-self.last_sample>=.019:
            self.last_sample=now
            # Use original output-angle packets for fitting. Reconstructed zero
            # feedback is useful for control, not independent calibration data.
            raw_q=np.asarray(data.get('extra',{}).get('feedback_reconstruction',{}).get('raw_positions',q))
            if raw_q.shape!=(6,) or not np.isfinite(raw_q).all():
                raise RuntimeError('Calibration stopped: raw output encoder feedback is invalid')
            if self.kind=='gravity':
                sample=self.modules[0].ProbeSample(t=self.elapsed+elapsed,joint=self.joint,direction=segment['direction'],
                    q_target=float(target[axis]),q=float(raw_q[axis]),dq=float(dq[axis]),tau_meas=float(data['efforts'][axis]),
                    tau_kp=0.,tau_gravity=self.cad.torques(raw_q)[axis],q_full=tuple(raw_q))
            else:
                sample=self.modules[1].SweepSample(t=self.elapsed+elapsed,joint=self.joint,q=float(raw_q[axis]),
                    dq=float(dq[axis]),tau_meas=float(data['efforts'][axis]),q_des=float(target[axis]),
                    dq_des=float(velocity[axis]),tau_gravity=self.gravity.torques(raw_q)[axis])
            self.samples.append(sample)
        return target,velocity

    def _fit(self):
        try:
            if len(self.samples)<20:raise ValueError('Insufficient settled samples; increase dwell or motion range')
            if self.kind=='gravity':
                report=self.modules[0].identify_joint_gravity(self.samples,torque_source='motor_torque')
                metrics={k:float(getattr(report,k)) for k in ('rmse_cad','rmse_calibrated','static_friction_mean','static_friction_p85')}
                curve=report.decomposition
                curves={k:getattr(curve,k).tolist() for k in ('theta_grid','gravity_measured','gravity_cad','gravity_fitted','stiction_profile')}
            else:
                report=self.modules[1].identify_joint_friction(self.samples,max_harmonics=2,
                    inertia_scale=self.gravity.joint(self.joint).scale,v0=self.model.joint(self.joint).v0)
                metrics={k:float(getattr(report,k)) for k in ('rmse_total','rmse_stribeck','rmse_cogging','rmse_modulation')}
                curves={k:getattr(report.decomposition,k).tolist() for k in ('theta_grid','speeds','mean_frictions')}
            candidate=self.model.with_joint(self.joint,report.model)
            # Curve arrays are retained in the downloadable report; the state
            # stream only carries concise fit metrics and candidate coefficients.
            text=yaml.safe_dump(candidate.to_dict(),allow_unicode=True,sort_keys=False)
            (self.directory/'candidate.yaml').write_text(text)
            (self.directory/'curves.json').write_text(json.dumps(curves,allow_nan=False))
            with self.c._lock:
                if self._cancelled.is_set():return
                self.candidate=candidate
                self.result=dict(metrics=metrics,model=report.model.to_dict(),applied=False,
                    application_requires='disabled motors',source_hash=self.source_hash,
                    note='Fit uses measured joint torque and the original vendor identification algorithm; evaluate residuals before applying.')
                self.status='succeeded';self.phase='complete';self.active=False
                self.progress_elapsed=self.duration
                self.c._operation=None;self.c._mode='idle';self.c._tracking(False)
                self._persist()
        except Exception as exc:
            with self.c._lock:
                if not self._cancelled.is_set():self.cancel(str(exc))

    def start_zero(self):
        def run():
            try:
                self.phase='zeroing'
                if self.c.backend.name=='hardware':
                    self.raw.calibrate_gripper_zero()
                else:
                    # No simulated object is grasped; zero only when the measured
                    # jaw separation is already physically closed.
                    if abs(self.c.backend.read()['gripper']['width'])>.001:
                        raise RuntimeError('Close the simulated gripper before zero calibration')
                with self.c._lock:
                    if self._cancelled.is_set():return
                    self.result=dict(applied=True,note='Device closed-zero procedure completed; motors remain disabled')
                    self.status='succeeded';self.phase='complete';self.active=False
                    self.c._operation=None;self._persist()
            except Exception as exc:
                with self.c._lock:
                    if not self._cancelled.is_set():self.cancel(str(exc))
        self._thread=threading.Thread(target=run,name='gripper-zero',daemon=True)
        self._thread.start()

    def apply(self):
        self.c._require_idle('applying calibration')
        if self.status!='succeeded' or self.kind=='gripper_zero' or self.result is None:
            raise RuntimeError('A successful fitted calibration is required')
        if self.c.backend.read()['enabled']:
            raise RuntimeError('Support the arm and disable motors before applying calibration')
        if self.c.backend.name=='hardware':
            self.raw.require_disabled_tuning()
            if self.source is None:raise RuntimeError('No configured calibration destination')
            if hashlib.sha256(self.source.read_bytes()).hexdigest()!=self.source_hash:
                raise RuntimeError('Source calibration changed since collection; refusing to overwrite it')
            original=self.source.read_bytes()
            (self.directory/'previous.yaml').write_bytes(original)
            try:
                tmp=self.source.with_suffix('.dashboard.tmp')
                tmp.write_bytes((self.directory/'candidate.yaml').read_bytes());tmp.replace(self.source)
                self.raw.reload_calibration()
                b=self.c.backend
                if hasattr(b,'feedforward'):
                    if self.kind=='friction':b.feedforward.friction=self.candidate
                    else:b.feedforward.static=[self.candidate.joint(j).static_friction for j in range(1,7)]
            except Exception:
                self.source.write_bytes(original)
                self.raw.reload_calibration()
                raise
        else:
            b=self.c.backend
            if self.kind=='gravity':
                b._gravity_model=self.candidate
                b._static_frictions=[self.candidate.joint(j).static_friction for j in range(1,7)]
            else:b._friction_model=self.candidate
        self.result['applied']=True
        self._persist()
        return self.snapshot()
