"""Spawning helpers of the world reset (SceneResetter spawns a static Gazebo model with them): a Pose, and the SDF
text of a model to spawn as a free body or static."""
import xml.etree.ElementTree as ET
from pathlib import Path

from geometry_msgs.msg import Pose

from sobits_sim_worlds.sim_control.gz_cli import quaternion_from_euler
from sobits_sim_worlds.assets.sdf_models import resolve_uri


def build_pose(x, y, z, yaw):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    o = pose.orientation
    o.x, o.y, o.z, o.w = quaternion_from_euler(0.0, 0.0, yaw)
    return pose


def build_spawn_sdf(model_uri, entity_name, is_static=False):
    """The SDF text of a model to spawn under entity_name, static or a free body."""
    model_sdf_path = resolve_uri(model_uri)
    root = ET.fromstring(Path(model_sdf_path).read_text(encoding='utf-8'))
    model = root.find('model')
    if model is None:
        raise RuntimeError(f'No model tag was found in: {model_sdf_path}')

    model.set('name', entity_name)
    static_element = model.find('static')
    if static_element is None:
        static_element = ET.SubElement(model, 'static')
    static_element.text = 'true' if is_static else 'false'
    return ET.tostring(root, encoding='unicode')

