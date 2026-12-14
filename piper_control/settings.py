"""Bounded runtime settings and explicit, robot-scoped saved workspaces.

The controller lock serializes these updates with motion admission and publishing.
Settings that alter static support torque require disabled motors. No saved file
is automatically applied to an already enabled arm on process startup.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path
import re
import time

import numpy as np

from .model import matrix_from_pose


def plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, tuple):
        return list(value)
    if isinstance(value, np.generic):
        return value.item()
    return copy.deepcopy(value)


class RuntimeSettings:
    def __init__(self, controller, directory=None):
        from .hold_guardian import state_directory
        self.controller = controller
        self.backend = controller.backend
        self.fields = {}
        self.revision = 0
        identity = getattr(self.backend, 'namespace', self.backend.name).strip('/').replace('/', '_')
        self.identity = dict(backend=self.backend.name, robot=identity,
                             end_effector=controller.model.end_effector)
        self.directory = Path(directory) if directory else state_directory() / 'workspaces' / f'{self.backend.name}_{identity}'
        self._build()

    def _add(self, key, label, group, obj, attr, low=0., high=1., *, unit='', mode='idle', boolean=False, nullable=False):
        def read():
            return plain(getattr(obj, attr))
        def write(value):
            old = getattr(obj, attr)
            if isinstance(old, np.ndarray): value = np.asarray(value, dtype=float)
            elif isinstance(old, tuple): value = tuple(value)
            setattr(obj, attr, value)
        value = read()
        self.fields[key] = dict(label=label, group=group, min=low, max=high, unit=unit,
                                mode=mode, type='boolean' if boolean else 'number', nullable=nullable,
                                size=len(value) if isinstance(value, list) else None, read=read, write=write)

    def _build(self):
        c, b = self.controller, self.backend
        if getattr(b, 'velocity_guard_available', False):
            self.fields['motion.motor_velocity_guard'] = dict(
                label='实测电机速度停止门槛', group='运动与到位', min=.005, max=3.,
                unit='rad/s', mode='idle', type='number', nullable=True, size=None,
                read=lambda: b.motor_velocity_guard_limit, write=c._configure_velocity_guard)
        self._add('motion.joint_velocity', '关节速度上限', '运动与到位', c.planner, 'velocity_limits', .001, float(max(c.model.velocity)), unit='rad/s', nullable=True)
        self.fields['motion.joint_velocity']['element_nullable'] = True
        self.fields['motion.joint_velocity']['element_max']=c.model.velocity.tolist()
        for attr, label, lo, hi, unit in [
            ('stream_timeout', '实时指令超时', .02, 1., 's'),
            ('goal_timeout', '到位等待超时', .1, 900., 's'),
            ('goal_velocity_tolerance', '到位速度容差', .0001, .2, 'rad/s'),
            ('goal_velocity_window', '到位速度 RMS 窗口', 0., 5., 's'),
            ('goal_settle_time', '连续稳定时间', .01, 360., 's'),
            ('joint_goal_tolerances', '逐轴到位容差', .00001, .1, 'rad'),
            ('tcp_position_tolerance', 'TCP 到位容差', .00001, .05, 'm')]:
            self._add('motion.'+attr, label, '运动与到位', c, attr, lo, hi, unit=unit,
                      nullable=attr=='tcp_position_tolerance')
        raw = getattr(b, 'raw', b)
        if hasattr(raw, 'kp'):
            self._add('motor.kp', '位置增益 Kp', '电机增益', raw, 'kp', 0., 500., unit='Nm/rad', mode='disabled')
            if hasattr(b, '_hold_kd'):
                self._add('motor.kd', '静止阻尼 Kd', '电机增益', b, '_hold_kd', .0001, 100., unit='Nm/(rad/s)', mode='disabled')
                self._add('motor.moving_kd', '运动阻尼 Kd', '电机增益', b, '_moving_kd', .0001, 100., unit='Nm/(rad/s)')
                self._add('motor.settling_kd_increment', '收敛阶段附加阻尼', '电机增益', b, '_settling_kd_increment', 0., 1., unit='Nm/(rad/s)')
                self._add('motor.gain_ramp_rate', '阻尼切换速率', '电机增益', b, '_gain_rate', .1, 5., unit='Kd/s')
            else:
                self._add('motor.kd', '阻尼 Kd', '电机增益', raw, 'kd', .0001, 100., unit='Nm/(rad/s)', mode='disabled')
        integral = getattr(b, 'integral', getattr(b, '_integral', None))
        if integral is not None:
            self._add('integral.settling_unwind', '到位等待期间只回退积分', '跟踪修正',
                      integral, 'settling_unwind', boolean=True)
            self._add('integral.reference_unwind', '回退时计入保持参考补偿', '跟踪修正',
                      integral, 'reference_unwind', boolean=True)
            for attr, label, lo, hi, unit in [
                ('gains','积分增益',0.,2.,'1/s'), ('limit','积分偏置上限',.00001,.03,'rad'),
                ('rate','积分变化速率',.00001,.01,'rad/s'), ('deadband','积分死区',.0001,.01,'rad'),
                ('max_velocity','积分速度门限',.00001,.5,'rad/s'),
                ('unwind_gains','积分超调回退比例',0.,1.,''),
                ('unwind_rate','积分超调回退速率',.0001,.1,'rad/s'),
                ('unwind_lead_time','积分回退预测时间',0.,.1,'s'),
                ('motor_lead_limit','电机先行估计上限',0.,.005,'rad'), ('motor_lead_time','电机先行衰减时间',.05,2.,'s')]:
                self._add('integral.'+attr,label,'跟踪修正',integral,attr,lo,hi,unit=unit,nullable=attr=='max_velocity')
        brake = getattr(b, 'settling_brake', None)
        if brake is not None:
            for attr, label, lo, hi, unit in [
                ('gains', '收敛制动比例', 0., 1., 'Nm/(rad/s)'),
                ('limits', '收敛制动力矩上限', .001, .1, 'Nm'),
                ('rate', '制动力矩增长速率', .1, 2., 'Nm/s')]:
                self._add('settling_brake.'+attr, label, '跟踪修正', brake, attr, lo, hi, unit=unit)
        ff = getattr(b, 'feedforward', None)
        if ff is not None:
            for attr,key,label,lo,hi,unit in [
                ('scale','reference_friction_scale','目标速度摩擦补偿比例',0.,1.,''),
                ('friction_factors','friction_factors','逐轴摩擦补偿系数',0.,2.,''),
                ('stiction_velocity_epsilon','stiction_velocity_epsilon','目标速度静摩擦平滑尺度（0 沿用模型）',0.,.1,'rad/s'),
                ('friction_velocity_margin','friction_velocity_margin','摩擦前馈反馈速度超出量（0 关闭衰减）',0.,.1,'rad/s'),
                ('friction_position_margin','friction_position_margin','摩擦前馈输出角领先量（0 关闭衰减）',0.,.005,'rad'),
                ('friction_rise_rate','friction_rise_rate','驱动方向摩擦前馈增长速率（0 关闭）',0.,4.,'Nm/s'),
                ('limits','torque_limits','前馈力矩上限',.001,4.,'Nm'),
                ('prediction','spatial_prediction','齿槽相位预测时间',0.,.02,'s'),
                ('decay','spatial_decay','齿槽补偿速度衰减',.01,1.,'rad/s')]:
                self._add('compensation.'+key,label,'补偿',ff,attr,lo,hi,unit=unit)
            self._add('compensation.velocity_remainder','MIT 速度量化补偿','补偿',ff,'remainder',boolean=True)
            from .backends.motor_feedback import MotorPhaseEstimator
            self.fields['compensation.phase_filter_hz']=dict(label='电机相位滤波截止频率',group='补偿',min=0.,max=30.,
                unit='Hz · 0 关闭',mode='idle',type='number',nullable=False,size=None,
                read=lambda:ff.phase.cutoff_hz if ff.phase else 0.,
                write=lambda value:setattr(ff,'phase',MotorPhaseEstimator(value) if value else None))
            self._add('mapping.time_aligned','反馈时间对齐','编码器映射',b,'_aligned_mapping',boolean=True)
            self._add('mapping.learning_enabled','学习反馈坐标偏移','编码器映射',b,'_mapping_learning_enabled',boolean=True)
            for attr,label,low,high in [('rate','映射更新速率',.001,.2),('cutoff_hz','映射滤波频率',1.,10.)]:
                def write(value,a=attr):
                    setattr(b.mapper,a,value);b._mapping_options[a]=value
                self.fields['mapping.'+attr]=dict(label=label,group='编码器映射',min=low,max=high,
                    unit='rad/s' if attr=='rate' else 'Hz',mode='idle',type='number',nullable=False,size=None,
                    read=lambda a=attr:getattr(b.mapper,a),write=write)
        elif b.name == 'simulation':
            if b._reference_friction_scale is not None:
                self._add('compensation.reference_friction_scale','目标速度摩擦补偿比例','补偿',b,'_reference_friction_scale')
                self._add('compensation.friction_factors','逐轴摩擦补偿系数','补偿',b,'_reference_friction_factors',0.,2.)
                self._add('compensation.stiction_velocity_epsilon','目标速度静摩擦平滑尺度（0 沿用模型）','补偿',
                          b,'_reference_stiction_velocity_epsilon',0.,.1,unit='rad/s')
                self._add('compensation.friction_velocity_margin','摩擦前馈反馈速度超出量（0 关闭衰减）','补偿',
                          b,'_reference_friction_velocity_margin',0.,.1,unit='rad/s')
                self._add('compensation.friction_position_margin','摩擦前馈输出角领先量（0 关闭衰减）','补偿',
                          b,'_reference_friction_position_margin',0.,.005,unit='rad')
                self._add('compensation.friction_rise_rate','驱动方向摩擦前馈增长速率（0 关闭）','补偿',
                          b,'_reference_friction_rise_rate',0.,4.,unit='Nm/s')
            if b._reference_limits is not None:
                self._add('compensation.torque_limits','前馈力矩上限','补偿',b,'_reference_limits',.001,4.,unit='Nm')
        dynamics = ff.dynamics if ff is not None else getattr(b, '_dynamics', None)
        if dynamics:
            for attr,label,lo,hi,unit in [('scale','惯性前馈比例',0.,1.,''),
                    ('cutoff','加速度滤波截止频率',1.,50.,'Hz'),
                    ('max_acceleration','前馈加速度上限',1.,100.,'rad/s²')]:
                self._add('dynamics.'+attr,label,'动力学前馈',dynamics,attr,lo,hi,unit=unit)
        if b.name == 'simulation':
            for key,attr,label,lo,hi in [
                ('gravity_scale','_gravity_scale','重力补偿比例',0.,1.),
                ('friction_scale','_friction_scale','原驱动摩擦补偿比例',0.,1.),
                ('s_a','_adaptive_amount','自适应刚度比例',0.,5.),
                ('adaptive_stiffness_b','_adaptive_b','刚度误差尺度',.001,1.),
                ('adaptive_stiffness_power','_adaptive_power','刚度衰减指数',.1,10.),
                ('offset_ramp_s','_offset_ramp_s','刚度渐入时间',0.,10.),
                ('friction_error_epsilon','_error_epsilon','摩擦位置误差门限',0.,.5),
                ('friction_velocity_epsilon','_velocity_epsilon','摩擦速度门限',0.,.5)]:
                self._add('driver.'+key,label,'原驱动',b,attr,lo,hi,mode='disabled')
        elif b.name == 'hardware':
            for key,label,lo,hi in [
                ('gravity_scale','重力补偿比例',0.,1.), ('friction_scale','原驱动摩擦补偿比例',0.,1.),
                ('s_a','自适应刚度比例',0.,5.), ('adaptive_stiffness_b','刚度误差尺度',.001,1.),
                ('adaptive_stiffness_power','刚度衰减指数',.1,10.), ('offset_ramp_s','刚度渐入时间',0.,10.),
                ('friction_error_epsilon','摩擦位置误差门限',0.,.5),
                ('friction_velocity_epsilon','摩擦速度门限',0.,.5),
                ('target_velocity_cutoff_hz','目标速度滤波截止频率',.001,100.),
                ('wrench_estimation_enabled','力/力矩估计',0.,1.)]:
                def read(k=key):
                    d = raw.read()['extra']['driver']
                    # A disabled driver acknowledges new setpoints but does not
                    # advance its applied compensation until MIT output resumes.
                    # Editing/saving must use acknowledged setpoints, not ramps.
                    if k in ('gravity_scale','friction_scale') and getattr(raw,k,None) is not None:
                        return getattr(raw,k)
                    cached=getattr(raw,'_runtime_driver_parameters',{})
                    if k in cached:return cached[k]
                    return d.get(k+'_applied', d.get(k, getattr(raw,'_runtime_driver_parameters',{}).get(k,d.get('configuration', {}).get(k))))
                self.fields['driver.'+key] = dict(label=label,group='原驱动',min=lo,max=hi,unit='',
                    mode='disabled',type='boolean' if key=='wrench_estimation_enabled' else 'number',
                    nullable=False,size=None,read=read,write=None)

    def values(self):
        return {k:v['read']() for k,v in self.fields.items()}

    def snapshot(self):
        c = self.controller
        d=c.backend.read().get('extra',{}).get('driver',{})
        applied={'driver.'+key:d[key+'_applied'] for key in ('gravity_scale','friction_scale','s_a') if key+'_applied' in d}
        return dict(revision=self.revision, identity=self.identity, values=self.values(),
                    fields={k:{n:v for n,v in f.items() if n not in ('read','write')} for k,f in self.fields.items()},
                    profiles=self.profiles(), frames=c.frames(), applied=applied,
                    note='Fields marked live may update during motion; other updates require idle control. Static support settings require disabled motors. Saved workspaces are applied explicitly.')

    def validate(self, changes):
        if not isinstance(changes, dict) or set(changes)-self.fields.keys():
            raise ValueError('Unknown parameter name')
        values = self.values()
        key = 'motion.motor_velocity_guard'
        if key in changes and changes[key] != values[key] and (
                len(changes) != 1 or (values[key] is not None and changes[key] is not None)):
            raise ValueError('Change the velocity guard alone; clear it before setting a new limit')
        for key,value in changes.items():
            f = self.fields[key]
            if value is None and f['nullable']:
                values[key] = None
                continue
            if f['type']=='boolean':
                if type(value) is not bool: raise ValueError(key+' requires a boolean')
            else:
                items = value if f['size'] is not None else [value]
                if not isinstance(items,list) or (f['size'] is not None and len(items)!=f['size']):
                    raise ValueError(key+' has an invalid vector length')
                if not all((v is None and f.get('element_nullable')) or
                           (type(v) in (int,float) and math.isfinite(v) and f['min']<=v<=f['max']) for v in items):
                    raise ValueError(f"{key} requires finite values in {f['min']}..{f['max']}")
            values[key] = value
        # Backends without an RMS velocity window omit that optional field.
        if values.get('motion.goal_velocity_window', 0.)+values['motion.goal_settle_time'] > values['motion.goal_timeout']:
            raise ValueError('Velocity window and dwell must fit the goal timeout')
        self.controller.planner.validate_velocity_limits(values['motion.joint_velocity'])
        phase=values.get('compensation.phase_filter_hz',0.)
        if phase!=0 and not 1<=phase<=30:
            raise ValueError('Motor phase filter must be 0 (off) or within 1..30 Hz')
        if 'compensation.stiction_velocity_epsilon' in values:
            from .backends.reference_friction import velocity_epsilons
            velocity_epsilons(values['compensation.stiction_velocity_epsilon'])
        if 'compensation.friction_velocity_margin' in values:
            from .backends.reference_friction import velocity_margins
            velocity_margins(values['compensation.friction_velocity_margin'])
        if 'compensation.friction_position_margin' in values:
            from .backends.reference_friction import position_margins
            position_margins(values['compensation.friction_position_margin'])
        if 'compensation.friction_rise_rate' in values:
            from .backends.friction_rise import friction_rise_rates
            friction_rise_rates(values['compensation.friction_rise_rate'])
        if 'motor.moving_kd' in values and max(abs(h-m) for h,m in zip(values['motor.kd'],values['motor.moving_kd'])) > 2*values['motor.gain_ramp_rate']:
            raise ValueError('Motion damping must reach hold damping within two seconds')
        if 'motor.settling_kd_increment' in values and any(
                h+s > 100 or s > 2*values['motor.gain_ramp_rate']
                for h, s in zip(values['motor.kd'], values['motor.settling_kd_increment'])):
            raise ValueError('Settling damping must stay within 100 and return to hold within two seconds')
        integral = getattr(self.backend,'integral',getattr(self.backend,'_integral',None))
        if integral is not None and max(map(abs, integral.bias)) > values['integral.limit']:
            raise ValueError('Integral limit is below the retained hold bias; the hold target cannot be clipped')
        return values

    def apply(self, changes, revision=None, frames=None):
        c = self.controller
        if revision is not None and revision != self.revision:
            raise RuntimeError('Parameters changed since reading; refresh before applying')
        values = self.validate(changes)
        old = self.values()
        changed = {k:v for k,v in changes.items() if v!=old[k]}
        if frames is not None or not changed or any(self.fields[k]['mode'] != 'live' for k in changed):
            c._require_idle('changing parameters')
        if any(not k.startswith('motion.') for k in changed):
            c._require_no_hold_reference()
        if frames is not None:
            if not isinstance(frames,dict) or set(frames)-{'tool','reference','tcp'}:
                raise ValueError('Invalid saved coordinate frames')
            for name,value in frames.items():
                if name == 'tcp':
                    continue
                matrix = matrix_from_pose(value)
                if name=='tool' and np.linalg.norm(matrix[:3,3])>1:
                    raise ValueError('Tool offset must be within 1 m')
            if 'tcp' in frames:
                from robot_application_toolkit.tcp_configuration import require_stationary
                candidate = c.model.tcp_configuration.changed(tcp=frames['tcp'])
                if 'tool' in frames and not np.allclose(candidate.matrix(),matrix_from_pose(frames['tool']),rtol=0,atol=1e-12):
                    raise ValueError('Saved TCP configuration and tool pose disagree')
                require_stationary(c.backend.read())
                frames = dict(reference=frames.get('reference'),tcp=candidate.snapshot(),revision=c._frame_revision)
        validated_frames = c.validate_frames(**frames) if frames is not None else None
        data = c.backend.read()
        if not data.get('connected'):
            raise RuntimeError('Fresh robot feedback required to apply parameters')
        restricted = [k for k in changed if self.fields[k]['mode']=='disabled']
        if data['enabled'] and restricted:
            raise RuntimeError('Disable motors with the arm supported before changing: '+', '.join(restricted))
        if restricted and hasattr(c.backend,'require_disabled_tuning'):
            c.backend.require_disabled_tuning()
        remote = {k[7:]:v for k,v in changed.items() if self.fields[k]['write'] is None}
        if remote:
            c.backend.configure_driver_parameters(remote)
        for key,value in changed.items():
            if self.fields[key]['write'] is not None:
                self.fields[key]['write'](value)
        if 'motor.kd' in changed:
            raw = getattr(c.backend,'raw',c.backend)
            raw.kd = np.asarray(values['motor.kd']) if isinstance(raw.kd,np.ndarray) else list(values['motor.kd'])
        if frames is not None:
            c._commit_frames(*validated_frames)
        if changed:
            self.revision += 1
            c._epoch += 1
        return dict(accepted=True, changed=list(changed), **self.snapshot())

    def _path(self, name):
        if not isinstance(name,str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,64}',name):
            raise ValueError('Profile name must use 1..64 letters, digits, underscores or hyphens')
        return self.directory / (name+'.json')

    def profiles(self):
        if not self.directory.exists(): return []
        return sorted(p.stem for p in self.directory.glob('*.json') if re.fullmatch(r'[A-Za-z0-9_-]{1,64}',p.stem))

    def save(self, name):
        path = self._path(name)
        frames = self.controller.frames()
        payload = dict(version=1,identity=self.identity, timestamp=time.time(),values=self.values(),
                       frames={k:frames[k] for k in ('tool','reference','tcp')})
        path.parent.mkdir(parents=True,exist_ok=True)
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(payload,indent=2,allow_nan=False)+'\n')
        temporary.replace(path)
        return dict(saved=name,profiles=self.profiles())

    def load(self, name):
        path = self._path(name)
        if not path.is_file(): raise KeyError(name)
        content=path.read_bytes()
        payload = json.loads(content)
        if payload.get('version')!=1 or payload.get('identity')!=self.identity:
            raise ValueError('Saved workspace belongs to a different robot, backend or format')
        self.validate(payload['values'])
        payload['content_hash']=hashlib.sha256(content).hexdigest()
        return payload

    def restore(self, name, revision=None, content_hash=None):
        payload = self.load(name)
        if content_hash is not None and content_hash!=payload['content_hash']:
            raise RuntimeError('Saved profile changed since preview; read it again before restoring')
        return self.apply(payload['values'],revision,frames=payload['frames'])
