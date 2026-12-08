"""
Step lists for the Pick and Place skills.

No ROS in here, so the geometry can be unit-tested on its own. The heights are
the ones tuned for pick_place_node.py and are imported from there so both
versions always use the same numbers.
"""
from dataclasses import dataclass

from manipulation_pipeline.pick_place_node import PickPlaceNode

TCP_OFFSET = PickPlaceNode.TCP_OFFSET
APPROACH_HEIGHT = PickPlaceNode.APPROACH_HEIGHT
GRASP_HEIGHT = PickPlaceNode.GRASP_HEIGHT
PLACE_CLEARANCE = PickPlaceNode.PLACE_CLEARANCE


@dataclass(frozen=True)
class Step:
    """One step of a skill: an arm move, a gripper command or a scene change."""

    name: str
    kind: str                # 'move', 'gripper' or 'scene'
    position: tuple = None   # fingertip target (x, y, z) for 'move'
    linear: bool = False     # straight-line move for 'move'
    close: bool = False      # close (True) or open (False) for 'gripper'
    operation: str = ''      # 'attach' or 'detach' for 'scene'


def pick_steps(object_position):
    """Return the steps that grasp a box whose centre is at object_position."""
    x, y, z = object_position
    above = (x, y, z + APPROACH_HEIGHT)
    return [
        Step('open-gripper', 'gripper', close=False),
        Step('approach-pick', 'move', above),
        Step('descend-pick', 'move', (x, y, z + GRASP_HEIGHT), linear=True),
        Step('grasp', 'gripper', close=True),
        Step('attach-object', 'scene', operation='attach'),
        Step('retreat-pick', 'move', above, linear=True),
    ]


def place_steps(surface_position, object_size):
    """Return the steps that set the held box down on the surface at surface_position."""
    x, y, z = surface_position
    # the fingertips hold the box at its centre, so stop half a box above the
    # surface, plus a small clearance so it is released rather than pressed down
    place_z = z + object_size / 2.0 + PLACE_CLEARANCE
    above = (x, y, place_z + APPROACH_HEIGHT)
    return [
        Step('approach-place', 'move', above),
        Step('descend-place', 'move', (x, y, place_z), linear=True),
        Step('release', 'gripper', close=False),
        Step('detach-object', 'scene', operation='detach'),
        Step('retreat-place', 'move', above, linear=True),
    ]


def flange_target(fingertip_position):
    """Return the flange position that puts the fingertips at fingertip_position."""
    x, y, z = fingertip_position
    return (x, y, z + TCP_OFFSET)
