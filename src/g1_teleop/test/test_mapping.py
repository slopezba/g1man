from math import nan

import pytest

from g1_teleop.mapping import ZERO, Edges, JoyMapping


def sample(mapping, *, hat=0., lb=False, rb=False, y=False, now=0.):
    return mapping.ingest(
        [0.25, 0.5, 0., -0.75, 1., 0., hat], [0, 0, 0, y, lb, rb], now,
    )


def test_controller_toggle_is_a_combo_edge():
    mapping = JoyMapping()
    assert sample(mapping, y=True) == Edges()
    assert sample(mapping, y=True, rb=True).toggle
    assert not sample(mapping, y=True, rb=True).toggle
    sample(mapping, rb=True)
    assert sample(mapping, y=True, rb=True).toggle


@pytest.mark.parametrize('hat,hand', [(1., 0), (-1., 1)])
def test_dpad_edges_and_independent_modifiers(hat, hand):
    mapping = JoyMapping()
    assert sample(mapping, hat=hat) == Edges()
    assert sample(mapping, hat=hat, rb=True) == Edges(False, hand, True)
    assert sample(mapping, hat=hat, rb=True) == Edges()
    assert sample(mapping, hat=hat, lb=True) == Edges(False, hand, False)
    assert sample(mapping, hat=hat, lb=True) == Edges()
    assert sample(mapping, hat=hat, lb=True, rb=True) == Edges()
    assert sample(mapping, hat=-hat, rb=True) == Edges(False, 1 - hand, True)


def test_velocity_and_timeout():
    mapping = JoyMapping()
    assert mapping.velocity(0.) == ZERO
    sample(mapping)
    assert mapping.velocity(0.49) == pytest.approx((0.2, 0.15, -0.1, 0., 0., -0.05))
    assert mapping.velocity(0.5) == ZERO
    sample(mapping, lb=True, now=1.)
    assert mapping.velocity(1.) == pytest.approx((0., 0., 0., 0.15, 0.2, 0.))
    assert mapping.velocity(1.5) == ZERO


def test_remapping_and_invalid_axes():
    mapping = JoyMapping(axes={'surge': 0, 'sway': 1, 'heave': -1, 'yaw': 9, 'hat_horizontal': 8},
                         linear_gain=0.4)
    assert mapping.ingest([0.5, nan], [], 0.) == Edges()
    assert mapping.velocity(0.) == (0.2, 0., 0., 0., 0., 0.)


def test_triggers_follow_cirtesub_layout_and_joy_timeout():
    mapping = JoyMapping()
    mapping.ingest([0., 0., 1., 0., 0., 1.], [], 1.)
    assert mapping.hand_velocity(1.) == 0.
    mapping.ingest([0., 0., 1., 0., 0., -1.], [], 2.)
    assert mapping.hand_velocity(2.) == 1.
    assert mapping.hand_velocity(2.5) == 0.
    mapping.ingest([0., 0., 0., 0., 0., 1.], [], 3.)
    assert mapping.hand_velocity(3.) == -0.5
    mapping.ingest([0., 0., -1.], [], 4.)
    assert mapping.hand_velocity(4.) == 0.


def test_hand_closure_starts_at_grasp_and_holds_after_trigger_use():
    from g1_teleop.mapping import HandClosure

    hand = HandClosure([0.] * 7, list(range(7)), 1.)
    other = HandClosure([0.] * 7, list(range(7)), 1.)
    assert not hand.commanded
    hand.advance(-0.25)
    assert hand.commanded
    assert hand.positions() == [0.75 * joint for joint in range(7)]
    hand.advance(0.)
    assert hand.closure == 0.75
    assert not other.commanded
    hand.advance(-2.)
    assert hand.positions() == [0.] * 7
    hand.advance(2.)
    assert hand.positions() == list(range(7))


def test_nominal_toggle_edges():
    mapping = JoyMapping()
    axes = [0.5, -0.5, 1., 0., 1., 1., 0., 0.]
    assert mapping.ingest(axes, [0, 0, 1, 0, 0, 0], 0.).nominal == 0
    assert mapping.ingest(axes, [0, 0, 1, 0, 0, 0], 0.).nominal is None
    assert mapping.ingest(axes, [0, 1, 1, 0, 0, 0], 0.).nominal is None
    assert mapping.ingest(axes, [0, 1, 0, 0, 1, 0], 0.).nominal is None
    assert mapping.ingest(axes, [0, 1, 0, 0, 0, 0], 0.).nominal == 1


@pytest.mark.parametrize('lb,axis,joint,scale', [
    (False, 0, 0, 0.3),
    (False, 1, 1, -0.3),
    (False, 4, 2, -0.3),
    (False, 3, 3, -0.3),
    (True, 4, 4, 0.3),
    (True, 3, 5, -0.3),
    (True, 1, 6, 0.3),
    (True, 0, None, 0.),
])
def test_nominal_layer_axes(lb, axis, joint, scale):
    mapping = JoyMapping()
    axes = [0.] * 8
    axes[axis] = 0.5
    mapping.ingest(axes, [0, 0, 0, 0, lb, 0], 1.)
    expected = [0.] * 7
    if joint is not None:
        expected[joint] = 0.5 * scale
    assert mapping.joint_velocity(1.) == pytest.approx(expected)
    assert mapping.joint_velocity(1.5) == [0.] * 7


def test_nominal_layer_switch_and_dpad():
    mapping = JoyMapping()
    axes = [0.5, 0.5, 1., 0.5, 0.5, 1., 1., 1.]
    assert mapping.ingest(axes, [], 0.) == Edges()
    assert mapping.joint_velocity(0.) == pytest.approx(
        [0.15, -0.15, -0.15, -0.15, 0., 0., 0.])
    assert mapping.ingest(axes, [0, 0, 0, 0, 1, 0], 0.1) == Edges(False, 0, False)
    assert mapping.joint_velocity(0.1) == pytest.approx(
        [0., 0., 0., 0., 0.15, -0.15, 0.15])
    axes[1] = nan
    mapping.ingest(axes, [0, 0, 0, 0, 1, 0], 0.2)
    assert mapping.joint_velocity(0.2) == [0.] * 7
    mapping.ingest([0.01] * 8, [], 0.3)
    assert mapping.joint_velocity(0.3) == [0.] * 7


def test_nominal_feedback_hold_and_restore():
    from g1_teleop.mapping import NominalControl

    names = list('abcdefg')
    nominal = NominalControl(names, [0.] * 7)
    moving = [0.3] + [0.] * 6
    assert nominal.command(moving, 0., .5) is None
    nominal.feedback(names[::-1], list(range(7)), 1.)
    assert nominal.command(moving, 1., .5) == (list(range(6, -1, -1)), moving)
    nominal.feedback(names, [1.] * 7, 1.1)
    assert nominal.command([0.] * 7, 1.1, .5) == ([1.] * 7, [0.] * 7)
    assert nominal.command([0.] * 7, 1.2, .5) is None
    nominal.command(moving, 1.2, .5)
    assert nominal.command(moving, 2., .5) == ([1.] * 7, [0.] * 7)
    assert nominal.restore() == ([0.] * 7, [0.] * 7)
