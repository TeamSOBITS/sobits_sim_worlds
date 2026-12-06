"""Entities of a MuJoCo scene for mujoco.sim_server (ADR 0002), read from the scene MJCF; standard library only.

  robot   the scene's first worldbody body (mujoco.scene puts the robot first), named after the scene
          (model="scene_<name>"), fixed: its pose is the one in the file
  free    every other body with a free joint: the world's (gz-mujoco names them after links, link_17) and the pool
          objects of <custom><text name="sobits_pool"> (mujoco.scene --object), which start parked

A pose is (x, y, z, qx, qy, qz, qw), as geometry_msgs. An entity's pose is its model's pose: a pool object's body sits
at model pose * link offset (the link pose in the model file), as Gazebo places a model's link.
"""
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Optional

from sobits_sim_worlds.mujoco.scene import POOL_TEXT, is_free
from sobits_sim_worlds.sim_control.profiles import park_pose

IDENTITY = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)


@dataclass(frozen=True)
class Entity:
    name: str                       # entity name = MuJoCo body name
    model: Optional[str]            # pool: the model it was made from; world bodies: None
    offset: tuple = IDENTITY        # body pose in the model frame
    slot: int = 0                   # park slot (delete)

    @property
    def pooled(self):
        return self.model is not None


@dataclass(frozen=True)
class Scene:
    robot: str
    robot_pose: tuple
    entities: dict                  # name -> Entity, pool objects first (their slots), then the world's free bodies

    def initially_present(self):
        """Names present after a reset: the world's free bodies (pool objects start parked)."""
        return {n for n, e in self.entities.items() if not e.pooled}

    def of_model(self, model):
        """Pool objects made from model, in slot order."""
        return [e for e in self.entities.values() if e.model == model]


def _pose(body):
    """(x, y, z, qx, qy, qz, qw) of a body's pos / quat (MJCF quat is w x y z)."""
    x, y, z = (float(v) for v in body.get('pos', '0 0 0').split())
    w, qx, qy, qz = (float(v) for v in body.get('quat', '1 0 0 0').split())
    return (x, y, z, qx, qy, qz, w)


def parse_pool(text):
    """'entity model ox oy oz qw qx qy qz;...' -> [(entity, model, offset pose)]."""
    out = []
    for line in filter(None, (s.strip() for s in text.split(';'))):
        entity, model, *v = line.split()
        x, y, z, w, qx, qy, qz = (float(f) for f in v)
        out.append((entity, model, (x, y, z, qx, qy, qz, w)))
    return out


def read(scene_path):
    """Scene of a mujoco.scene MJCF."""
    root = ET.parse(scene_path).getroot()
    wb = root.find('worldbody')
    robot_body = next(b for b in wb if b.tag == 'body')
    name = root.get('model', '')
    robot = name[len('scene_'):] if name.startswith('scene_') else robot_body.get('name')
    text = root.find(f"custom/text[@name='{POOL_TEXT}']")
    pool = parse_pool(text.get('data', '')) if text is not None else []
    entities = {e: Entity(e, m, off, slot) for slot, (e, m, off) in enumerate(pool)}
    robot_bodies = set(robot_body.iter('body'))
    for body in wb.iter('body'):
        n = body.get('name')
        if body not in robot_bodies and is_free(body) and n and n not in entities:
            entities[n] = Entity(n, None, IDENTITY, len(entities))
    return Scene(robot, _pose(robot_body), entities)


def park(entity):
    """Model pose of an entity's park slot."""
    return park_pose(entity.slot) + (0.0, 0.0, 0.0, 1.0)


# ---------------------------------------------------------------- pose algebra (x, y, z, qx, qy, qz, qw)

def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def rotate(q, v):
    x, y, z, _ = qmul(qmul(q, (*v, 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def compose(a, b):
    """a * b: pose b given in frame a, in a's parent frame."""
    p = rotate(a[3:], b[:3])
    return (a[0] + p[0], a[1] + p[1], a[2] + p[2]) + qmul(a[3:], b[3:])


def inverse(a):
    q = (-a[3], -a[4], -a[5], a[6])
    p = rotate(q, a[:3])
    return (-p[0], -p[1], -p[2]) + q


def body_pose(entity, model_pose):
    return compose(model_pose, entity.offset)


def model_pose(entity, body_pose_):
    return compose(body_pose_, inverse(entity.offset))
