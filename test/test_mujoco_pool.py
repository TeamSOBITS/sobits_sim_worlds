"""MuJoCo scene pool (ADR 0002): mujoco.scene --object bodies, mujoco.entities as sim_server reads them, the pose
algebra of link offsets, and the free_joints plugins YAML. Standard library + PyYAML; MuJoCo itself not needed.

  python3 -m pytest test/test_mujoco_pool.py
"""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sobits_sim_worlds.mujoco import entities as E  # noqa: E402
from sobits_sim_worlds.mujoco import plugins, scene  # noqa: E402
from sobits_sim_worlds.sim_control import profiles  # noqa: E402

ROBOT = '''<mujoco model="bot"><compiler angle="radian" meshdir="meshes"/>
  <asset><mesh name="base" file="base.stl"/></asset>
  <worldbody><body name="base_link" pos="0 0 0.1"><geom type="mesh" mesh="base"/>
    <body name="arm"><joint name="j1"/><geom type="box" size=".1 .1 .1"/></body></body></worldbody>
  <keyframe><key name="home" qpos="0.5"/></keyframe></mujoco>'''
WORLD = '''<mujoco model="arena"><compiler meshdir="assets"/>
  <default><default class="unused"/></default>
  <worldbody><geom name="floor" type="plane" size="5 5 .1"/>
    <body name="link_3" pos="1 2 0.5"><freejoint name="fj"/><geom type="box" size=".1 .1 .1"/></body></worldbody>
</mujoco>'''
MODEL = '''<mujoco model="mug"><compiler meshdir="assets" texturedir="assets"/>
  <default><default class="unused"/></default>
  <asset><texture name="grid" type="2d" builtin="checker" width="8" height="8"/>
    <material name="grid" texture="grid"/>
    <texture name="skin" type="2d" file="skin.png"/><material name="skin" class="unused" texture="skin"/>
    <mesh name="mug" file="mug.obj"/></asset>
  <worldbody><geom name="floor" type="plane" size="0 0 .05" material="grid" pos="0 0 -1"/>
    <body name="link" pos="0 0 0.2" quat="0 1 0 0">
      <geom name="g" class="unused" type="mesh" mesh="mug" material="skin"/>
      <freejoint name="freejoint"/></body></worldbody></mujoco>'''


@pytest.fixture
def files(tmp_path):
    (tmp_path / 'robots/bot').mkdir(parents=True)
    (tmp_path / 'robots/bot/bot.xml').write_text(ROBOT)
    (tmp_path / 'arena').mkdir()
    (tmp_path / 'arena/arena.xml').write_text(WORLD)
    (tmp_path / 'models/mug').mkdir(parents=True)
    (tmp_path / 'models/mug/mug.xml').write_text(MODEL)
    return tmp_path


def test_parse_objects():
    assert scene.parse_objects(['a=mug b=bowl', 'c=mug,mug']) == {'a': 'mug', 'b': 'bowl', 'c': 'mug', 'mug': 'mug'}


def test_pool_scene(files):
    out = scene.write(files / 'arena/arena.xml', files / 'robots/bot/bot.xml', (0, 0, 0, 0),
                      objects={'cup_a': 'mug', 'cup_b': 'mug'})
    root = ET.parse(out).getroot()
    a = root.find(".//body[@name='cup_a']")
    assert a.find('freejoint').get('name') == 'cup_a_joint'
    g = a.find('geom')
    assert (g.get('name'), g.get('mesh'), g.get('material'), g.get('class')) == ('cup_a/g', 'cup_a/mug', 'cup_a/skin',
                                                                                   'cup_a/unused')
    names = {e.get('name') for e in root.find('asset')}
    assert {'cup_a/mug', 'cup_a/skin', 'cup_b/skin'} <= names and not any('grid' in n for n in names)
    mesh = root.find("asset/mesh[@name='cup_a/mug']").get('file')
    assert mesh == str(files / 'models/mug/assets/mug.obj')
    assert root.find("default/default[@class='cup_b/unused']") is not None
    assert root.find(".//geom[@name='floor']") is not None and len(root.findall(".//geom[@name='cup_a/floor']")) == 0
    # parked in slots 0 and 1, link offset on top; the keyframe follows the document order of the free joints
    px, py, pz = profiles.park_pose(1)
    assert [float(v) for v in root.find(".//body[@name='cup_b']").get('pos').split()] == [px, py, pz + 0.2]
    qpos = [float(v) for v in root.find("keyframe/key[@name='home']").get('qpos').split()]
    assert len(qpos) == 1 + 3 * 7 and qpos[:1] == [0.5] and qpos[1:4] == [1, 2, 0.5]
    assert qpos[-7:-4] == [px, py, pz + 0.2]


def test_pool_name_clash(files):
    with pytest.raises(SystemExit, match='already a body'):
        scene.write(files / 'arena/arena.xml', files / 'robots/bot/bot.xml', (0, 0, 0, 0), objects={'link_3': 'mug'})


def test_entities(files):
    out = scene.write(files / 'arena/arena.xml', files / 'robots/bot/bot.xml', (1, 2, 0, 0), name='bot_1',
                      objects={'cup_a': 'mug'})
    s = E.read(out)
    assert s.robot == 'bot_1' and s.robot_pose[:3] == (1, 2, 0.1)
    assert list(s.entities) == ['cup_a', 'link_3']
    cup, link = s.entities['cup_a'], s.entities['link_3']
    assert (cup.model, cup.slot, link.model, link.slot) == ('mug', 0, None, 1)
    assert s.initially_present() == {'link_3'} and s.of_model('mug') == [cup]
    assert cup.offset[:3] == (0, 0, 0.2) and cup.offset[3:] == (1, 0, 0, 0)  # quat "0 1 0 0" (w x y z)


def _close(a, b):
    return all(math.isclose(x, y, abs_tol=1e-9) for x, y in zip(a, b))


def test_pose_algebra():
    e = E.Entity('cup', 'mug', (0, 0, 0.2, 1, 0, 0, 0))
    yaw90 = (1, 2, 0, 0, 0, math.sqrt(0.5), math.sqrt(0.5))
    body = E.body_pose(e, yaw90)
    assert _close(body[:3], (1, 2, 0.2))
    assert _close(E.model_pose(e, body), yaw90)
    off = E.Entity('x', 'm', (0.1, 0, 0, 0, 0, 0, 1))
    assert _close(E.body_pose(off, yaw90)[:3], (1, 2.1, 0))  # the offset turns with the model
    assert _close(E.park(e)[:3], profiles.park_pose(0))


def test_plugins_yaml(tmp_path):
    base = tmp_path / 'base.yaml'
    base.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'mujoco_plugins': {
        'cameras': {'type': 'C'}, 'free_joints': {'type': plugins.TYPE, 'body_names': ['cup']}}}}}))
    out = plugins.write(base, ['cup', 'link_3'], tmp_path / 'out.yaml')
    got = yaml.safe_load(Path(out).read_text())['/**']['ros__parameters']['mujoco_plugins']
    assert got['cameras'] == {'type': 'C'} and got['free_joints']['body_names'] == ['cup', 'link_3']
    fresh = plugins.with_free_joints({}, ['a'])['/**']['ros__parameters']['mujoco_plugins']['free_joints']
    assert fresh == {'type': plugins.TYPE, 'publish_rate': 100.0, 'body_names': ['a']}
