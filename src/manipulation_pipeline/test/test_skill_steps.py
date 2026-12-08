import pytest

from manipulation_pipeline.skill_steps import (
    APPROACH_HEIGHT, flange_target, pick_steps, PLACE_CLEARANCE, place_steps, TCP_OFFSET)


def _moves(steps):
    return [s for s in steps if s.kind == 'move']


def test_pick_steps_order():
    names = [s.name for s in pick_steps((0.5, 0.0, 0.02))]
    assert names == ['open-gripper', 'approach-pick', 'descend-pick',
                     'grasp', 'attach-object', 'retreat-pick']


def test_pick_descends_in_a_straight_line_to_the_object_centre():
    steps = {s.name: s for s in pick_steps((0.5, 0.1, 0.02))}
    assert steps['approach-pick'].position == pytest.approx((0.5, 0.1, 0.02 + APPROACH_HEIGHT))
    assert steps['approach-pick'].linear is False
    assert steps['descend-pick'].position == pytest.approx((0.5, 0.1, 0.02))
    assert steps['descend-pick'].linear is True
    assert steps['retreat-pick'].linear is True
    assert steps['grasp'].close is True
    assert steps['attach-object'].operation == 'attach'


def test_place_height_leaves_half_the_object_and_clearance_above_surface():
    size = 0.04
    steps = {s.name: s for s in place_steps((0.0, 0.5, 0.10), size)}
    expected_z = 0.10 + size / 2.0 + PLACE_CLEARANCE
    assert steps['descend-place'].position == pytest.approx((0.0, 0.5, expected_z))
    assert steps['approach-place'].position[2] == pytest.approx(expected_z + APPROACH_HEIGHT)
    assert steps['release'].close is False
    assert steps['detach-object'].operation == 'detach'


def test_place_height_follows_object_size():
    small = {s.name: s for s in place_steps((0.0, 0.5, 0.10), 0.02)}
    large = {s.name: s for s in place_steps((0.0, 0.5, 0.10), 0.06)}
    assert large['descend-place'].position[2] - small['descend-place'].position[2] == \
        pytest.approx(0.02)


def test_every_move_has_a_target_and_others_do_not():
    for steps in (pick_steps((0.5, 0.0, 0.02)), place_steps((0.0, 0.5, 0.1), 0.04)):
        for step in steps:
            assert (step.position is not None) == (step.kind == 'move')


def test_flange_target_adds_tcp_offset():
    assert flange_target((0.5, 0.0, 0.02)) == pytest.approx((0.5, 0.0, 0.02 + TCP_OFFSET))


def test_only_moves_next_to_the_object_are_linear():
    pick_linear = [s.name for s in _moves(pick_steps((0.5, 0.0, 0.02))) if s.linear]
    place_linear = [s.name for s in _moves(place_steps((0.0, 0.5, 0.1), 0.04)) if s.linear]
    assert pick_linear == ['descend-pick', 'retreat-pick']
    assert place_linear == ['descend-place', 'retreat-place']
