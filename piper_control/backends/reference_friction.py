"""Per-axis reference stiction shaping using the upstream friction model."""
import math


def velocity_epsilons(values=None):
    """Zero inherits the existing model/arm setting; positive values use rad/s."""
    values = (0.,)*6 if values is None else values
    if (not isinstance(values, (list, tuple)) or len(values) != 6
            or any(type(v) not in (int, float) or not math.isfinite(v)
                   or (v != 0 and not .0001 <= v <= .1) for v in values)):
        raise ValueError('Reference stiction velocity epsilon requires six zeros or values in 0.0001..0.1 rad/s')
    return tuple(map(float, values))


def velocity_margins(values=None):
    """Zero disables feedback attenuation; positive margins use rad/s."""
    values = (0.,)*6 if values is None else values
    if (not isinstance(values, (list, tuple)) or len(values) != 6
            or any(type(v) not in (int, float) or not math.isfinite(v)
                   or (v != 0 and not .001 <= v <= .1) for v in values)):
        raise ValueError('Reference friction velocity margin requires six zeros or values in 0.001..0.1 rad/s')
    return tuple(map(float, values))


def position_margins(values=None):
    """Zero disables attenuation; positive margins are output-joint radians."""
    values = (0.,)*6 if values is None else values
    if (not isinstance(values, (list, tuple)) or len(values) != 6
            or any(type(v) not in (int, float) or not math.isfinite(v)
                   or (v != 0 and not .0001 <= v <= .005) for v in values)):
        raise ValueError('Reference friction position margin requires six zeros or values in 0.0001..0.005 rad')
    return tuple(map(float, values))


def validate_position_feedback(sample, desired, margins, reference):
    """A moving selected axis requires a fresh output sample and nominal reference.

    At rest the reference friction is zero: retain the original hold freshness.
    Aggregate kernel age is conservative and includes every output packet.
    """
    sample.validate()
    if any(margin and abs(v) > 1e-6 for margin, v in zip(margins, desired)):
        from .motor_feedback import _six
        if reference is None:
            raise ValueError('Nominal output reference required for position attenuation')
        _six(reference)
        if sample.age > .03:
            raise RuntimeError('Fresh output position feedback within 30 ms is required')


def attenuate_reference_friction_position(torques, desired, reference, measured, margins):
    """Remove driving friction after output joints pass the current reference.

    Velocity returning to zero cannot restore driving effort while the output
    remains ahead. Opposing effort and the original trajectory remain unchanged.
    This sampled gate does not predict breakaway or certify physical accuracy.
    """
    gains = [1.]*6
    if any(margin and abs(v) > 1e-6 for margin, v in zip(margins, desired)):
        from .motor_feedback import _six
        if reference is None:
            raise ValueError('Nominal output reference required for position attenuation')
        reference, measured = _six(reference), _six(measured)
        for i, (torque, velocity, margin) in enumerate(zip(torques, desired, margins)):
            if margin and abs(velocity) > 1e-6 and torque*velocity > 0:
                lead = max(0., math.copysign(1., velocity)*(measured[i]-reference[i]))
                gains[i] = max(0., 1.-lead/margin)
    return [t*g for t, g in zip(torques, gains)], gains


def attenuate_reference_friction(torques, desired, measured, margins):
    """Remove driving effort when measured motion outruns its reference.

    Only same-direction effort is reduced. Opposing effort, physical feedback,
    and reference velocity stay unchanged. This sampled response is not a hard
    speed bound; delay and restored effort can still affect physical stability.
    """
    gains = []
    for torque, reference, velocity, margin in zip(torques, desired, measured, margins):
        gain = 1.
        if margin and reference and torque*reference > 0:
            excess = max(0., math.copysign(1., reference)*velocity-abs(reference))
            gain = max(0., 1.-excess/margin)
        gains.append(gain)
    return [torque*gain for torque, gain in zip(torques, gains)], gains


def validate_velocity_feedback(sample, desired, margins):
    """Keep legacy position freshness; tighten velocity age only when used.

    A zero reference produces no friction effort and must keep the original
    hold path. Hardware provides per-motor kernel timestamps. Legacy samples
    without separate timestamps use their conservative aggregate age.
    """
    sample.validate()
    if any(margin and abs(velocity) > 1e-6 for margin, velocity in zip(margins, desired)):
        ages = sample.motor_age or (sample.age,)
        if any(age > .03 for age in ages):
            raise RuntimeError('Fresh motor velocity feedback within 30 ms is required')


def reference_friction(model, positions, desired, epsilons, **common):
    """Override only the stiction velocity scale, never the physical velocity.

    Group equal settings to reuse the vendor's complete vector calculation.
    A zero entry preserves even a nondefault caller/model epsilon. Kinetic
    friction, cogging and the physical plant keep their original inputs.
    """
    result = [0.]*6
    for epsilon in sorted(set(epsilons)):
        options = dict(common)
        if epsilon:
            options['velocity_epsilon'] = epsilon
        torques = model.torques(positions, desired, target_velocities=desired, **options)
        for joint, value in enumerate(epsilons):
            if value == epsilon:
                result[joint] = torques[joint]
    return result
