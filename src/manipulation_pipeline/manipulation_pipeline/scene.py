"""Planning-scene messages shared by pick_place_node and the skill server."""
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from shape_msgs.msg import SolidPrimitive


def object_scene(frame_id, object_id, position, size):
    """Return a planning-scene diff that adds a box of edge `size` at `position`."""
    obj = CollisionObject()
    obj.header.frame_id = frame_id
    obj.id = object_id
    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = [float(size)] * 3
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
    pose.orientation.w = 1.0
    obj.primitives.append(box)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD

    scene = PlanningScene()
    scene.is_diff = True
    scene.world.collision_objects.append(obj)
    return scene


def attached_object_scene(link_name, object_id, touch_links, operation):
    """
    Return a planning-scene diff that attaches (ADD) or detaches (REMOVE) the object.

    While attached, the object moves with `link_name` and is collision-checked
    as part of the robot. The touch links (hand and fingers) may touch it.
    """
    attached = AttachedCollisionObject()
    attached.link_name = link_name
    attached.object.id = object_id
    attached.object.operation = operation
    attached.touch_links = list(touch_links)

    scene = PlanningScene()
    scene.is_diff = True
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects.append(attached)
    return scene
