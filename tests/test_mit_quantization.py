"""Independent packet/affine-law checks; no robot, middleware, or simulation."""
import copy
import math

import pytest
from piper_x_driver import _core
from piper_control.backends.mit_quantization import assess_quantization_correction


def command():
    offset = [-.02,.01,-.015,.003,-.006,.002]
    q = [.123,-.345,.567,.789,-.321,.456]
    return dict(position=[a+b for a,b in zip(q,offset)], velocity=[0.,.004,-.03,.01,-.1,.2],
                kp=[150.,360.,360.,72.,9.,7.5],kd=[6.9,13.8,17.3,.918,.52,.017],
                torque=[0.,.01,-.01,0.,0.,.02],gravity_offset=offset)


def independently_decode(packet, axis):
    # Avoid using the implementation's decoder for acceptance.
    bits = int.from_bytes(bytes(packet['data']), 'big')
    gain = _core.MIT_GAIN_SCALE[axis]
    return dict(p=((bits >> 48) & 65535)*25/65535-12.5,
                v=((bits >> 36) & 4095)*90/4095-45,
                kp=((bits >> 24) & 4095)*500/4095*gain,
                kd=(((bits >> 12) & 4095)*10/4095-5)*gain,
                t=((bits & 4095)*32/4095-16)*_core.JOINT_TORQUE_C[axis])


def test_zero_fraction_preserves_all_original_bytes_and_input():
    c=command();saved=copy.deepcopy(c)
    r=assess_quantization_correction(c,[0.]*6)
    assert c == saved
    assert r['frames'] == r['original_frames']
    native=_core.encode_mit_command(*(c[k] for k in ('position','velocity','kp','kd','torque','gravity_offset')))
    assert [bytes(f['data']) for f in r['frames']] == [f['data'] for f in native]
    assert r['bounds_passed'] and not r['hardware_io'] and not r['physical_precision_accepted']


def test_full_correction_preserves_pd_slopes_and_meets_half_quantum_everywhere():
    c=command();r=assess_quantization_correction(c,[1.]*6,max_change_nm=1)
    for i,(before,after) in enumerate(zip(r['original_frames'],r['frames'])):
        b,a=independently_decode(before,i),independently_decode(after,i)
        assert {k:a[k] for k in ('p','v','kp','kd')} == {k:b[k] for k in ('p','v','kp','kd')}
        quantum=32*_core.JOINT_TORQUE_C[i]/4095
        # Exhaustive closest torque code, independent from proposed round().
        intended=(a['kp']*(c['position'][i]-c['gravity_offset'][i])
                  +c['gravity_offset'][i]*c['kp'][i]+a['kd']*c['velocity'][i]+c['torque'][i])
        choices=[a['kp']*a['p']+a['kd']*a['v']+(k*32/4095-16)*_core.JOINT_TORQUE_C[i] for k in range(4096)]
        actual=a['kp']*a['p']+a['kd']*a['v']+a['t']
        assert abs(actual-intended) == pytest.approx(min(abs(v-intended) for v in choices),abs=1e-12)
        for position,velocity in [(-1.,-.15),(0.,0.),(.8,.02),(1.2,.15)]:
            physical=a['kp']*(a['p']-position)+a['kd']*(a['v']-velocity)+a['t']
            wanted=intended-a['kp']*position-a['kd']*velocity
            assert abs(physical-wanted) <= quantum/2+1e-12


def test_selected_axis_only_and_finite_fraction_ramp_has_discrete_changes():
    c=command();previous=None;codes=[]
    for index in range(201):
        r=assess_quantization_correction(c,[0,0,0,index/200,0,0])
        assert r['bounds_passed']
        for i in (0,1,2,4,5):assert r['frames'][i] == r['original_frames'][i]
        row=r['rows'][3];codes.append(row['corrected_torque_code'])
        assert abs(row['interpolation_error_nm']) <= row['torque_quantum_nm']/2+1e-14
        if previous is not None:assert abs(row['equivalent_change_nm']-previous) <= row['torque_quantum_nm']+1e-14
        previous=row['equivalent_change_nm']
    assert 1 < len(set(codes)) < 201


def test_strict_equivalent_effort_bound_is_reported_as_failure():
    r=assess_quantization_correction(command(),[1.]*6,max_change_nm=.00001)
    assert not r['bounds_passed']
    assert any(not row['within_bound'] for row in r['rows'])


@pytest.mark.parametrize('bad',[math.nan,math.inf,-math.inf,True,None])
def test_nonfinite_or_nonnumeric_values_rejected_before_native_encoding(bad):
    c=command();c['position'][3]=bad
    with pytest.raises(ValueError):assess_quantization_correction(c,[1.]*6)


@pytest.mark.parametrize('field,value',[
    ('position',13.),('velocity',46.),('kp',501.),('kd',6*_core.MIT_GAIN_SCALE[3]),
    ('torque',18.),('gravity_offset',1.1),
])
def test_clipping_is_not_silently_compensated(field,value):
    c=command();c[field][3]=value
    with pytest.raises(ValueError,match='Clipped'):assess_quantization_correction(c,[0,0,0,1,0,0])


@pytest.mark.parametrize('field,value',[('kp',0.),('kd',0.),('kd',.001)])
def test_inactive_selected_impedance_rejected(field,value):
    c=command();c[field][3]=value
    with pytest.raises(ValueError,match='positive active'):assess_quantization_correction(c,[0,0,0,1,0,0])


def test_compensation_saturation_rejected():
    c=command();c['torque'][3]=16*_core.JOINT_TORQUE_C[3]
    with pytest.raises(ValueError,match='saturate'):assess_quantization_correction(c,[0,0,0,1,0,0])


@pytest.mark.parametrize('fractions',[[0]*5,[0,0,0,1.1,0,0],[0,0,0,-.1,0,0]])
def test_invalid_fraction_rejected(fractions):
    with pytest.raises(ValueError):assess_quantization_correction(command(),fractions)
