"""Pure paired planning must not block live state, hold ticks, or cancellation."""
import threading

import pytest

from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.load_preserving_stiffness import encode_supported_hold
from test_paired_holding_stiffness import EFFORT, IDENTITY, original_witness, rig, witness  # noqa: F401


def pending_plan(e, monkeypatch):
    import piper_control.paired_holding_stiffness as module
    original = module.prepare_checkpoint_set
    entered, release = threading.Event(), threading.Event()
    results, errors = [], []

    def prepare(*args, **kwargs):
        entered.set()
        if not release.wait(5):
            raise RuntimeError('test did not release pure planner')
        return original(*args, **kwargs)

    monkeypatch.setattr(module, 'prepare_checkpoint_set', prepare)
    token = e.c.acquire_control('planning-concurrency', 30)['token']
    target = list(e.raw.kp)
    target[2] += 1.5
    frames = encode_supported_hold(e.raw.kp, e.raw.kd, e.b._actuator,
                                   e.raw.driver['gravity_torque'])

    def start():
        try:
            with control_scope(token):
                results.append(e.c.paired_holding_stiffness(target, IDENTITY, EFFORT, frames))
        except BaseException as exc:
            errors.append(exc)

    thread = threading.Thread(target=start)
    thread.start()
    assert entered.wait(2)
    return token, release, thread, results, errors


def test_state_and_hold_tick_continue_during_pure_planning(rig, monkeypatch):
    e = rig
    _, release, planner, results, errors = pending_plan(e, monkeypatch)
    done = threading.Event()
    observed = []

    def feedback():
        observed.append(e.c.state())
        e.tick(3)
        done.set()

    reader = threading.Thread(target=feedback)
    reader.start()
    try:
        assert done.wait(.15), 'pure planning held the controller lock across state/tick'
        assert observed[0]['positions'] == e.raw.q
        assert not e.raw.path.exists(), 'preparation must not persist a pending hardware intent'
    finally:
        release.set()
        planner.join(3)
        reader.join(3)
    assert not planner.is_alive() and not reader.is_alive()
    assert not errors and len(results) == 1


def test_stop_cancels_pending_plan_without_committing_intent(rig, monkeypatch):
    e = rig
    token, release, planner, results, errors = pending_plan(e, monkeypatch)
    stopped = threading.Event()

    def stop():
        with control_scope(token):
            e.c.stop()
        stopped.set()

    stopper = threading.Thread(target=stop)
    stopper.start()
    try:
        assert stopped.wait(.15), 'stop waited for the pure planning process'
    finally:
        release.set()
        planner.join(3)
        stopper.join(3)
    assert not planner.is_alive() and not stopper.is_alive()
    assert errors and not results
    assert not e.raw.path.exists()
    assert not e.c.state()['holding_damping']['requires_restore']


@pytest.mark.parametrize('change', ['lease_expiry', 'reference', 'motor_position'])
def test_changed_preparation_is_rejected_without_intent(rig, monkeypatch, change):
    e = rig
    _, release, planner, results, errors = pending_plan(e, monkeypatch)
    # Changes are deliberately made while the pure worker is paused, with no
    # controller lock held by that worker. These are synthetic fixture values.
    changed = threading.Event()

    def invalidate():
        with e.c._lock:
            if change == 'lease_expiry':
                e.now[0] += 31
            elif change == 'reference':
                e.b._hold_reference_revision += 1
            else:
                e.raw.q[0] += .001
                e.receiver.refresh()
        changed.set()

    editor = threading.Thread(target=invalidate)
    editor.start()
    try:
        assert changed.wait(.15), 'preparation blocked current-state invalidation'
    finally:
        release.set()
        planner.join(3)
        editor.join(3)
    assert not planner.is_alive() and not editor.is_alive()
    assert errors and not results
    assert not e.raw.path.exists()
    assert not e.c.state()['holding_damping']['requires_restore']
