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
