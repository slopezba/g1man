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
