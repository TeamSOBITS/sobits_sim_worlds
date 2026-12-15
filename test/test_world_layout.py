"""World layouts (ADR 0006): loading, extends, and the Gazebo / MuJoCo / Isaac composers."""
import math
import os
import re
import importlib.util
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from sobits_sim_worlds.assets import fuel
from sobits_sim_worlds.worldgen import compose, layout, usd_world
from sobits_sim_worlds.mujoco import world as mworld

PKG = Path(__file__).resolve().parents[1]

SHELL = """<?xml version="1.0"?>
<sdf version="1.10" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <world name="w">
    <xacro:arg name="closed" default="false"/>
    <xacro:if value="$(arg closed)"><model name="ceiling"><static>true</static></model></xacro:if>
    <light type="directional" name="sun"/>
  </world>
</sdf>
"""


def write(d, name, text):
    p = d / name
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(text)
    return p


@pytest.fixture
def dirs(tmp_path):
    write(tmp_path / 'shells', 'w.world.xacro', SHELL)
    write(tmp_path / 'layouts', 'base.yaml', """shell: w
static:
  bed: {uri: "model://bed", pose: {x: 1, y: 2, z: 0, yaw: 1.5708}}
articulated:
  cushion: {uri: "model://cushion", pose: {x: 1, y: 2, z: 0.5}}
""")
    write(tmp_path / 'layouts', 'variant.yaml', """extends: base
closed: true
remove: [cushion]
static:
  bed: {uri: "model://bed", pose: {x: 3, y: 2}}
  chair: {uri: "model://chair", pose: {x: 0, y: 0}}
""")
    return tmp_path


def test_load_and_extends(dirs):
    base = layout.load('base', dirs / 'layouts')
    assert base.shell == 'w' and base.closed is None
    assert [m['name'] for m in base.static] == ['bed'] and [m['name'] for m in base.articulated] == ['cushion']
    assert base.static[0]['pose'] == {'x': 1.0, 'y': 2.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 1.5708}
    var = layout.load('variant', dirs / 'layouts')
    assert var.shell == 'w' and var.closed is True
    assert [(m['name'], m['pose']['x']) for m in var.models] == [('bed', 3.0), ('chair', 0.0)]


def test_bad_layouts(dirs):
    write(dirs / 'layouts', 'bad.yaml', 'shell: w\nstatic:\n  a: {pose: {x: 1}}\n')
    with pytest.raises(ValueError, match='no uri'):
        layout.load('bad', dirs / 'layouts')
    write(dirs / 'layouts', 'bad.yaml', 'extends: base\nremove: [nope]\n')
    with pytest.raises(ValueError, match='nope'):
        layout.load('bad', dirs / 'layouts')
    write(dirs / 'layouts', 'bad.yaml', 'extends: bad\n')
    with pytest.raises(ValueError, match='extends itself'):
        layout.load('bad', dirs / 'layouts')
    write(dirs / 'layouts', 'bad.yaml', 'shell: w\nstatic:\n  a: {uri: "model://a", pose: {x: 1, q: 2}}\n')
    with pytest.raises(ValueError, match='unknown pose'):
        layout.load('bad', dirs / 'layouts')


@pytest.mark.skipif(shutil.which('xacro') is None, reason='needs xacro')
def test_compose_sdf(dirs):
    var = layout.load('variant', dirs / 'layouts')
    world = ET.fromstring(layout.compose_sdf(var, shells_dir=dirs / 'shells')).find('world')
    incs = {i.findtext('name'): i for i in world.findall('include')}
    assert set(incs) == {'bed', 'chair'}
    assert incs['bed'].findtext('static') == '1' and incs['bed'].findtext('pose') == '3 2 0 0 0 0'
    assert world.find("model[@name='ceiling']") is not None  # closed: true from the layout
    open_world = ET.fromstring(layout.compose_sdf(var, closed=False, shells_dir=dirs / 'shells')).find('world')
    assert open_world.find("model[@name='ceiling']") is None


MODEL = """<mujoco model="m">
  <compiler meshdir="assets"/>
  <default><default class="unused"/></default>
  <asset><mesh name="m_mesh" file="m.obj"/></asset>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05" pos="0 0 -1"/>
    <body name="link" pos="0.1 0 0" quat="1 0 0 0">
      %s<geom name="visual" class="unused" type="mesh" mesh="m_mesh"/>
    </body>
  </worldbody>
</mujoco>
"""


def test_mujoco_place_and_compose(tmp_path):
    for m, joint in (('chair', ''), ('cushion', '<freejoint name="freejoint"/>')):
        write(tmp_path / 'mjcf' / 'models' / m, m + '.xml', MODEL % joint)
        write(tmp_path / 'mjcf' / 'models' / m / 'assets', 'm.obj', 'v 0 0 0\n')
    shell = write(tmp_path / 'mjcf' / 'shells' / 'w', 'w.xml',
                  '<mujoco model="w"><compiler meshdir="assets"/><worldbody><body name="wall"/></worldbody></mujoco>')
    pose = {'x': 1.0, 'y': 2.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': math.pi / 2}
    lay = layout.Layout(name='w', path=tmp_path, shell='w', models=[
        {'name': 'chair_a', 'uri': 'model://chair', 'pose': pose, 'static': True},
        {'name': 'chair_b', 'uri': 'model://chair', 'pose': dict(pose, x=5.0), 'static': True},
        {'name': 'cushion', 'uri': 'model://cushion', 'pose': pose, 'static': False}])
    out = mworld.compose(lay, shell, tmp_path / 'mjcf' / 'w' / 'w.xml', models_dir=tmp_path / 'mjcf' / 'models')
    root = ET.parse(out).getroot()
    bodies = {b.get('name'): b for b in root.find('worldbody').findall('body')}
    assert set(bodies) == {'wall', 'chair_a', 'chair_b', 'cushion'}
    x, y, z = (float(v) for v in bodies['chair_a'].get('pos').split())
    assert (round(x, 6), round(y, 6), round(z, 6)) == (1.0, 2.1, 0.0)  # the link offset 0.1 along x, turned 90 deg
    assert bodies['chair_a'].find('freejoint') is None
    assert bodies['cushion'].find('freejoint').get('name') == 'cushion_joint'
    lay.models[0]['static'] = False  # a static model placed dynamic gets a free joint
    root = ET.parse(mworld.compose(lay, shell, tmp_path / 'mjcf' / 'w' / 'w.xml',
                                   models_dir=tmp_path / 'mjcf' / 'models')).getroot()
    chair = next(b for b in root.find('worldbody').findall('body') if b.get('name') == 'chair_a')
    assert chair[0].tag == 'freejoint' and chair[0].get('name') == 'chair_a_joint'
    meshes = root.find('asset').findall('mesh')
    assert [m.get('name') for m in meshes] == ['chair/m_mesh', 'cushion/m_mesh']  # shared per model
    assert meshes[0].get('file') == '../../models/chair/assets/m.obj'  # relative to the output's meshdir
    assert root.find('worldbody').find('geom') is None  # the model files' helper floors are not copied


def test_usd_compose(tmp_path):
    shell = write(tmp_path / 'usd' / 'shells', 'w.usda', '#usda 1.0\n(\n    defaultPrim = "w"\n)\n\ndef "w"\n{\n}\n')
    write(tmp_path / 'usd' / 'models' / 'sofa', 'sofa.usda', """#usda 1.0
(
    defaultPrim = "sofa"
)

def Xform "sofa"
{
    def Xform "link" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    )
    {
        def Mesh "collision" (
            prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI"]
        )
        {
            uniform token physics:approximation = "convexDecomposition"
        }
    }
}
""")
    pose = {'x': 1.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': math.pi}
    lay = layout.Layout(name='w', path=tmp_path, shell='w', models=[
        {'name': 'room#sofa', 'uri': 'model://sofa', 'pose': pose, 'static': True},
        {'name': 'sofa_free', 'uri': 'model://sofa', 'pose': pose, 'static': False}])
    out = Path(usd_world.compose(lay, shell, tmp_path / 'usd' / 'w.usda'))
    text = out.read_text()
    assert '@shells/w.usda@' in text and 'over "w"' in text
    assert 'def Xform "room_sofa"' in text and 'string name = "room#sofa"' in text
    assert 'prepend references = @models/sofa/sofa.usda@' in text
    assert 'xformOp:rotateXYZ = (0, 0, 180)' in text and 'xformOp:translate = (1, 0, 0)' in text
    assert text.count('delete apiSchemas') == 1  # the static placement only
    assert text.count('physics:approximation = "none"') == 1  # a triangle mesh, as sdf2usd exports static meshes
    try:
        from pxr import Usd, UsdPhysics
    except ImportError:
        Usd = None
    if Usd is not None:  # the layer parses and the static placement loses its rigid body
        stage = Usd.Stage.Open(str(out))
        assert not stage.GetPrimAtPath('/w/room_sofa/link').HasAPI(UsdPhysics.RigidBodyAPI)
        assert stage.GetPrimAtPath('/w/sofa_free/link').HasAPI(UsdPhysics.RigidBodyAPI)
        approx = {n: stage.GetPrimAtPath('/w/%s/link/collision' % n).GetAttribute('physics:approximation').Get()
                  for n in ('room_sofa', 'sofa_free')}
        assert approx == {'room_sofa': 'none', 'sofa_free': 'convexDecomposition'}
    lay.models = [{'name': 'x', 'uri': 'model://sofa', 'pose': pose, 'static': False}]
    static_sofa = '#usda 1.0\n(\n    defaultPrim = "sofa"\n)\n\ndef Xform "sofa"\n{\n}\n'
    write(tmp_path / 'usd' / 'models' / 'sofa', 'sofa.usda', static_sofa)
    with pytest.raises(ValueError, match='cannot be made dynamic'):  # no model.sdf to take the mass from
        usd_world.compose(lay, shell, tmp_path / 'usd' / 'w.usda')


def test_usd_static_model_placed_dynamic(tmp_path, monkeypatch):
    shell = write(tmp_path / 'usd' / 'shells', 'w.usda', '#usda 1.0\n(\n    defaultPrim = "w"\n)\n\ndef "w"\n{\n}\n')
    write(tmp_path / 'usd' / 'models' / 'bin', 'bin.usda', '''#usda 1.0
(
    defaultPrim = "bin"
)

def Xform "bin"
{
    def Xform "link"
    {
        def Mesh "collision" (
            prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI"]
        )
        {
            uniform token physics:approximation = "none"
        }
    }
}
''')
    sdf = write(tmp_path, 'model.sdf', '<sdf version="1.10"><model name="bin"><static>true</static><link name="link">'
                '<inertial><pose>0 0 0.1 0 0 0</pose><mass>3</mass><inertia><ixx>0.1</ixx><iyy>0.2</iyy>'
                '<izz>0.3</izz></inertia></inertial></link></model></sdf>')
    monkeypatch.setattr(usd_world, 'model_sdf', lambda uri, usd: str(sdf))
    pose = {'x': 1.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
    lay = layout.Layout(name='w', path=tmp_path, shell='w', models=[
        {'name': 'bin', 'uri': 'model://bin', 'pose': pose, 'static': False}])
    text = Path(usd_world.compose(lay, shell, tmp_path / 'usd' / 'w.usda')).read_text()
    assert 'prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]' in text
    assert 'float physics:mass = 3' in text and 'point3f physics:centerOfMass = (0, 0, 0.1)' in text
    assert 'physics:approximation = "convexDecomposition"' in text
    try:
        from pxr import Usd, UsdPhysics
    except ImportError:
        return
    stage = Usd.Stage.Open(str(tmp_path / 'usd' / 'w.usda'))
    link = stage.GetPrimAtPath('/w/bin/link')
    assert link.HasAPI(UsdPhysics.RigidBodyAPI) and UsdPhysics.MassAPI(link).GetMassAttr().Get() == 3
    assert stage.GetPrimAtPath('/w/bin/link/collision').GetAttribute('physics:approximation').Get() == \
        'convexDecomposition'


def test_usd_spawnable_static_and_free(tmp_path, monkeypatch):
    """An Isaac spawn of a static model made free, and of a free model made static, goes through a small USD
    referencing the export with the overrides a world layer uses; a model already right is spawned as exported."""
    from sobits_sim_worlds.sim_control import profiles
    usd = write(tmp_path / 'usd' / 'models' / 'bin', 'bin.usda', '#usda 1.0\n(\n    defaultPrim = "bin"\n)\n\n'
                'def Xform "bin"\n{\n    def Xform "link"\n    {\n    }\n}\n')
    sdf = write(tmp_path, 'model.sdf', '<sdf version="1.10"><model name="bin"><static>true</static><link name="link">'
                '<inertial><mass>3</mass><inertia><ixx>0.1</ixx><iyy>0.2</iyy><izz>0.3</izz></inertia></inertial>'
                '</link></model></sdf>')
    monkeypatch.setattr(usd_world, 'model_sdf', lambda uri, usd: str(sdf))
    out_dir = tmp_path / 'usd_spawn'
    assert usd_world.spawnable(str(usd), 'model://bin', True, str(out_dir)) == str(usd)
    free = usd_world.spawnable(str(usd), 'model://bin', False, str(out_dir))
    assert free == str(out_dir / 'bin_free.usda')
    text = Path(free).read_text()
    assert 'defaultPrim = "bin"' in text and '@../usd/models/bin/bin.usda@' in text and 'physics:mass = 3' in text
    assert profiles.rigid_body_child(free) == 'link'  # the free copy's body is what a move sets
    assert profiles.profile('isaac').resolve_uri('model://bin', tmp_path) == free
    cup = write(tmp_path / 'usd' / 'models' / 'cup', 'cup.usda', '#usda 1.0\n(\n    defaultPrim = "cup"\n)\n\n'
                'def Xform "cup"\n{\n    def Xform "link" (\n        prepend apiSchemas = ["PhysicsRigidBodyAPI"]\n'
                '    )\n    {\n    }\n}\n')
    assert usd_world.spawnable(str(cup), 'model://cup', False, str(out_dir)) == str(cup)
    static = Path(usd_world.spawnable(str(cup), 'model://cup', True, str(out_dir))).read_text()
    assert 'delete apiSchemas = ["PhysicsRigidBodyAPI"' in static
    assert usd_world.spawnable(str(tmp_path / 'nope.usda'), 'model://nope', False, str(out_dir)).endswith('nope.usda')


def test_package_layouts_load():
    for name in layout.names():
        lay = layout.load(name)
        assert lay.shell_path().is_file(), lay.shell_path()
        assert lay.models or name == 'empty', name  # empty: the bare shell


def test_mujoco_model_pose_is_replaced(tmp_path):
    """sdf2mjcf bakes a model's own <pose> into its body; an include pose replaces it (SDFormat)."""
    half = math.sqrt(0.5)
    model = write(tmp_path, 'm.xml', '<mujoco><worldbody><body name="link" pos="0 0 0.1" quat="%.9f %.9f 0 0">'
                  '<geom type="box" size="1 1 1"/></body></worldbody></mujoco>' % (half, half))
    write(tmp_path, 'model.sdf', '<sdf version="1.10"><model name="m"><pose>0 0 0.1 1.5708 0 0</pose></model></sdf>')
    own = mworld.model_pose(str(model), 'simready://whatever')
    assert own[2] == pytest.approx(0.1) and own[3] == pytest.approx(1.5708)
    pose = {'x': 1.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
    (body,), _, _ = mworld.place_model(str(model), 'e', pose, True, own_pose=own)
    assert [round(float(v), 4) for v in body.get('pos').split()] == [1.0, 0.0, 0.0]
    assert [round(abs(float(v)), 4) for v in body.get('quat').split()] == [1.0, 0.0, 0.0, 0.0]


def test_variant(dirs):
    base = layout.load('base', dirs / 'layouts')
    shells = dirs / 'shells'
    assert layout.variant(base, False, shells) == (False, 'base', 'w')
    assert layout.variant(base, True, shells) == (True, 'base_closed', 'w_closed')
    var = layout.load('variant', dirs / 'layouts')  # closed: true in the layout wins, and is not in the tag
    assert layout.variant(var, False, shells) == (True, 'variant', 'w_closed')
    write(shells, 'w.world.xacro', SHELL.replace('<xacro:arg name="closed" default="false"/>', ''))
    assert layout.variant(base, True, shells) == (False, 'base', 'w')  # no closed arg: no closed variant


def test_compose_world_from_root(tmp_path):
    from sobits_sim_worlds.worldgen import compose
    root = tmp_path / 'export'
    write(root / 'mjcf' / 'models' / 'chair', 'chair.xml', MODEL % '')
    write(root / 'mjcf' / 'models' / 'chair' / 'assets', 'm.obj', 'v 0 0 0\n')
    pose = {'x': 1.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
    lay = layout.Layout(name='w', path=tmp_path, shell='rcw2026_arena', models=[
        {'name': 'c', 'uri': 'model://chair', 'pose': pose, 'static': True}])
    with pytest.raises(FileNotFoundError, match='not exported'):
        compose.world('mjcf', lay, False, root)
    write(root / 'mjcf' / 'shells' / 'rcw2026_arena', 'rcw2026_arena.xml',
          '<mujoco model="s"><compiler meshdir="assets"/><worldbody><body name="wall"/></worldbody></mujoco>')
    out = compose.world('mjcf', lay, False, root)
    assert out == root / 'mjcf' / 'w' / 'w.xml'
    names = {b.get('name') for b in ET.parse(out).getroot().find('worldbody').findall('body')}
    assert names == {'wall', 'c'}
    assert not [p for p in out.parent.iterdir() if p.name.startswith('.')]  # no temp file left
    assert compose.model_uris([lay]) == ['chair'] and compose.missing_models('usd', ['chair'], root) == ['chair']
    with pytest.raises(FileNotFoundError, match='not exported'):  # sdf from the export (a download): its shell
        compose.world('sdf', lay, False, root, sdf_export=True)
    write(root / 'sdf' / 'shells', 'rcw2026_arena.sdf', '<sdf version="1.10"><world name="s"/>\n</world></sdf>'
          .replace('/>\n</world>', '>\n</world>'))
    world = ET.parse(compose.world('sdf', lay, False, root, sdf_export=True)).getroot().find('world')
    assert [i.findtext('uri') for i in world.findall('include')] == ['model://chair']


@pytest.mark.skipif(shutil.which('xacro') is None, reason='needs xacro')
def test_gz_world_file_composes_layouts():
    from sobits_sim_worlds import launch_utils
    assert launch_utils.layout_name('rcw2026_arena.world.xacro') == 'rcw2026_arena'
    assert launch_utils.layout_name('/abs/rcw2026_arena.sdf') is None
    path = launch_utils.gz_world_file('rcw2026_arena', closed=True)
    try:
        world = ET.parse(path).getroot().find('world')
        names = {i.findtext('name') for i in world.findall('include')}
        assert 'dining_chair_n' in names and 'bed_cushion' not in names  # furniture only: a task's objects are spawned
        assert world.find("model[@name='arena_ceiling']") is not None  # closed:=true reached the shell
    finally:
        os.unlink(path)
    path = launch_utils.gz_world_file('rcw2026_arena', closed=False)
    try:
        assert ET.parse(path).getroot().find("world/model[@name='arena_ceiling']") is None
    finally:
        os.unlink(path)


def test_dump_round_trip(dirs, tmp_path):
    var = layout.load('variant', dirs / 'layouts')
    out = tmp_path / 'flat'
    write(out, 'variant.yaml', layout.dump(var))
    flat = layout.load('variant', out)  # no extends left: loads on its own
    assert (flat.shell, flat.closed, flat.models, flat.base) == (var.shell, var.closed, var.models, var.base)
    assert var.base == 'base'  # 'variant' extends 'base': the flat copy keeps its root


def test_shared_shell_takes_layout_name(tmp_path):
    from sobits_sim_worlds.worldgen import usd_world
    lay = layout.Layout(name='w', path=tmp_path, shell='arena_infra', models=[])
    text = "<sdf version='1.10'><world name='arena_infra'>\n</world></sdf>"
    assert "<world name='w'>" in layout.compose_sdf(lay, shell=text)  # a shell named after itself: the layout's name
    other = layout.Layout(name='w', path=tmp_path, shell='hri', models=[])
    assert "<world name='arena_infra'>" in layout.compose_sdf(other, shell=text)  # another world name is kept
    variant = layout.Layout(name='w_can', path=tmp_path, shell='arena_infra', models=[], base='w')
    assert "<world name='w'>" in layout.compose_sdf(variant, shell=text)  # a variant keeps its root's name
    shell = tmp_path / 'shells' / 'arena_infra.usda'
    write(shell.parent, shell.name, '#usda 1.0\n(\n    defaultPrim = "arena_infra"\n)\n\ndef "arena_infra"\n{\n}\n')
    out = (tmp_path / 'w.usda')
    usd_world.compose(lay, shell, out, models_dir=tmp_path)
    text = out.read_text()
    assert 'defaultPrim = "w"' in text and 'def "w" (' in text and '@shells/arena_infra.usda@' in text
    assert 'subLayers' not in text
    usd_world.compose(layout.Layout(name='arena_infra', path=tmp_path, shell='arena_infra'), shell, out, tmp_path)
    assert 'subLayers' in out.read_text() and 'over "arena_infra"' in out.read_text()  # same name: sublayered


def test_xacro_failure_raises(tmp_path):
    from sobits_sim_worlds.worldgen import xacro_expand
    bad = tmp_path / 'bad.world.xacro'
    bad.write_text('<sdf xmlns:xacro="http://www.ros.org/wiki/xacro"><xacro:undefined_macro/></sdf>')
    with pytest.raises(RuntimeError, match='xacro'):
        xacro_expand.expand(bad)


@pytest.mark.skipif(shutil.which('xacro') is None, reason='needs xacro')
def test_generated_world_is_removed_at_shutdown():
    from launch import LaunchContext
    from launch.events import Shutdown
    from sobits_sim_worlds import launch_utils
    path = launch_utils.gz_world_file('rcw2026_arena')
    assert launch_utils.is_generated(path) and not launch_utils.is_generated(__file__)
    (register,) = launch_utils.cleanup_on_shutdown(path, __file__)  # only the generated file is handled
    context = LaunchContext()
    for action in register.event_handler.handle(Shutdown(), context) or []:
        action.visit(context)
    assert not os.path.exists(path) and os.path.exists(__file__)


def test_doors_and_args(dirs):
    write(dirs / 'layouts', 'hri.yaml', """shell: w
doors: {upper: closed}
args: {who: none, seat: chair}
static:
  person: {uri: "model://${who}", pose: {x: 1}}
  seat: {uri: "model://${seat}"}
""")
    write(dirs / 'layouts', 'hri_shut.yaml', 'extends: hri\ndoors: {lower: closed}\nargs: {who: alice}\n')
    lay = layout.load('hri', dirs / 'layouts')
    assert [m['uri'] for m in lay.models] == ['model://chair']  # who: none leaves the person out
    assert layout.door_args(lay.doors) == {'door_upper': 'closed'}
    assert layout.variant(lay, False, dirs / 'shells')[2] == 'w_doors_upper_closed'
    lay = layout.load('hri', dirs / 'layouts', args={'who': 'bob', 'closed': 'true'})  # world_args; closed is ignored
    assert [m['uri'] for m in lay.models] == ['model://bob', 'model://chair']
    shut = layout.load('hri_shut', dirs / 'layouts')
    assert shut.doors == {'upper': 'closed', 'lower': 'closed'} and shut.models[0]['uri'] == 'model://alice'
    assert layout.variant(shut, False, dirs / 'shells')[2] == 'w_doors_lower_closed_upper_closed'
    assert 'doors' in layout.dump(shut) and '${' not in layout.dump(shut)
    write(dirs / 'layouts', 'bad.yaml', 'shell: w\ndoors: ajar\n')
    with pytest.raises(ValueError, match='doors'):
        layout.load('bad', dirs / 'layouts')
    write(dirs / 'layouts', 'bad.yaml', 'shell: w\nstatic:\n  a: {uri: "model://${nope}"}\n')
    with pytest.raises(ValueError, match='nope'):
        layout.load('bad', dirs / 'layouts')


def test_fuel_models_are_exported_by_name():
    """A layout's Fuel include is exported (USD / MJCF) and registered as fuel_<name>."""
    url = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Small Dry Bag Handle'
    assert compose.model_name(url) == 'fuel_small_dry_bag_handle'
    assert compose.model_name('model://chair/') == 'chair'
    assert compose.model_name('simready://mug') is None
    lay = layout.Layout(name='w', path=Path('w.yaml'), shell='s', models=[
        {'name': 'a', 'uri': url}, {'name': 'b', 'uri': 'model://chair'}, {'name': 'c', 'uri': 'toxsam://x'}])
    assert compose.model_uris([lay]) == ['chair', 'fuel_small_dry_bag_handle']
    assert compose.fuel_uris([lay]) == {'fuel_small_dry_bag_handle': url}
    named = 'model://fuel_small_dry_bag_handle'  # the name config/model_assets.yaml registers the Fuel model under
    assert fuel.is_fuel(named) and fuel.url(named) == url and compose.model_name(named) == 'fuel_small_dry_bag_handle'
    assert not fuel.is_fuel('model://dining_table') and fuel.url('model://dining_table') == 'model://dining_table'
    from sobits_sim_worlds.scene import spec
    assert compose.fuel_uris([layout.load('rcw2026_hri')]) == {}  # the bag is an object: the world's task has it
    hri = spec.add_to_world(layout.load('rcw2026_hri'), 'rcw2026_hri_objects')
    assert compose.fuel_uris([hri]) == {'fuel_small_dry_bag_handle': url}
    assert [t.name for t in spec.tasks_of('rcw2026_hri')] == ['rcw2026_hri_objects']
    short = 'fuel://OpenRobotics/Small Dry Bag Handle'
    assert fuel.url(short) == url and fuel.url(short + '/4') == url + '/4' and fuel.url(url) == url
    assert compose.model_name(short) == 'fuel_small_dry_bag_handle'
    m = {'name': 'bag', 'uri': short, 'static': False, 'pose': {k: 0.0 for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}}
    assert '<uri>%s</uri>' % url in layout.include_xml(m)
    assert '<uri>%s</uri>' % url in layout.include_xml(dict(m, uri=named))
    assert usd_world.model_usd(url, '/m') == '/m/fuel_small_dry_bag_handle/fuel_small_dry_bag_handle.usda'


def test_layouts_of_other_packages(tmp_path, monkeypatch):
    """A bare name is found in another package's registered layout folder; extends reaches back to this package's."""
    other = tmp_path / 'worlds'
    other.mkdir()
    (other / 'my_variant.yaml').write_text('extends: rcw2026_arena\nstatic:\n  extra: {uri: model://chair}\n')
    dirs = [layout.LAYOUTS_DIR, other]
    monkeypatch.setattr(layout, 'layout_dirs', lambda layouts_dir=None: [Path(layouts_dir)] if layouts_dir else dirs)
    assert 'my_variant' in layout.names() and layout.resolve('my_variant') == other / 'my_variant.yaml'
    lay = layout.load('my_variant')
    assert lay.shell == 'rcw2026_arena_infra' and lay.base == 'rcw2026_arena'
    assert [m['name'] for m in lay.models][-1] == 'extra'


def test_a_dynamic_key_is_refused(dirs):
    """A layout holds furniture: fixed (static:) or with moving parts (articulated:). Loose objects are a task's."""
    write(dirs / 'layouts', 'old.yaml', 'shell: w\ndynamic:\n  basket: {uri: "model://basket", pose: {x: 0, y: 0}}\n')
    with pytest.raises(ValueError, match='articulated'):
        layout.load('old', dirs / 'layouts')


def test_mjcf_articulated_furniture_stays_anchored(tmp_path):
    """Furniture with moving parts (a layout's articulated:) is exported without a free joint when its SDF anchors it
    to the world: placed, it gets none either, and its joints are kept."""
    model = write(tmp_path, 'washer.xml', '<mujoco model="washer"><worldbody><body name="body">'
                  '<geom size="0.1 0.1 0.1" type="box"/><body name="door"><joint name="hinge" type="hinge"/>'
                  '<geom size="0.1 0.1 0.1" type="box"/></body></body></worldbody></mujoco>')
    pose = {'x': 1.0, 'y': 2.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
    (body,), _, _ = mworld.place_model(str(model), 'washer', pose, False)
    assert body.get('name') == 'washer' and body.find('freejoint') is None
    assert [j.get('name') for j in body.iter('joint')] == ['washer/hinge']


def test_mjcf_textures_of_boxes_are_stretched_once(tmp_path):
    """sdf2mjcf's texuniform="true" repeats a floor texture once per metre: materials of boxes and planes get
    texuniform="false" (one image per face, as in Gazebo); a mesh's material is left alone."""
    from sobits_sim_worlds.export import mjcf_postprocess
    f = write(tmp_path, 'w.xml', '<mujoco><asset><material name="floor" texture="t" texuniform="true"/>'
              '<material name="can" texture="c" texuniform="true"/></asset><worldbody>'
              '<geom type="box" size="5 5 0.005" material="floor"/><geom type="mesh" mesh="m" material="can"/>'
              '</worldbody></mujoco>')
    assert mjcf_postprocess.process(f) == ['floor']
    text = f.read_text()
    assert 'name="floor" texture="t" texuniform="false"' in text and 'name="can" texture="c" texuniform="true"' in text
    assert mjcf_postprocess.process(f) == []


def test_mjcf_free_object_colliders_get_rolling_friction():
    """A free body's colliders (and its children's) get condim 6 and rolling friction, sliding / torsion kept; visual
    geoms and fixed bodies are left alone; applying it twice changes nothing."""
    from sobits_sim_worlds.export import mjcf_postprocess as mp
    text = ('<mujoco><worldbody><body name="shelf"><geom name="board" type="box" size="1 1 1"/></body>'
            '<body name="can"><freejoint/><geom name="col" type="cylinder" size="0.03 0.05" friction="0.8 0.02"/>'
            '<geom name="vis" contype="0" conaffinity="0"/><body name="lid"><geom name="lid_col" condim="3"/></body>'
            '</body></worldbody></mujoco>')
    out = mp.rolling_friction(text)
    geoms = {re.search(r'name="([^"]*)"', g).group(1): g for g in re.findall(r'<geom\b[^>]*>', out)}
    assert 'friction="0.8 0.02 %g" condim="6"' % mp.ROLLING_FRICTION in geoms['col']
    assert 'friction="1 0.005 %g" condim="6"' % mp.ROLLING_FRICTION in geoms['lid_col']
    assert 'condim' not in geoms['board'] and 'condim' not in geoms['vis']
    assert mp.rolling_friction(out) == out


@pytest.mark.skipif(shutil.which('xacro') is None, reason='needs xacro')
@pytest.mark.parametrize('shell, n_tiles', [('empty_infra', 0), ('rcjo2025_arena_infra', 4), ('rcw2026_arena_infra', 4)])
def test_the_floor_tiles_are_visual_only(shell, n_tiles):
    """The rule for every simulator: world_common.xacro gives the floor's one collision plane and its friction
    (ground_plane, no visual); the floor a shell shows is its own, visual only (empty_infra shows none)."""
    import subprocess
    src = Path(__file__).resolve().parents[1] / 'worlds' / 'shells' / (shell + '.world.xacro')
    world = ET.fromstring(subprocess.run(['xacro', str(src)], capture_output=True, text=True, check=True).stdout)[0]
    models = {m.get('name'): m for m in world.findall('model')}
    tiles = [m for n, m in models.items() if n.startswith('floor_plane')]
    assert len(tiles) == n_tiles and all(m.find('.//visual') is not None and m.find('.//collision') is None for m in tiles)
    planes = [c for m in models.values() for c in m.iter('collision') if c.find('geometry/plane') is not None]
    assert len(planes) == 1 and planes[0] in list(models['ground_plane'].iter('collision'))
    assert models['ground_plane'].find('.//visual') is None
    assert planes[0].findtext('surface/friction/ode/mu') == planes[0].findtext('surface/friction/ode/mu2') == '1'


def test_mjcf_gets_the_sky_colour_of_the_world(tmp_path):
    """One sky colour for every simulator: the SDF's <scene><background> (world_common.xacro's sky) becomes the
    MJCF's flat skybox; exporting again replaces it."""
    from sobits_sim_worlds.export import mjcf_postprocess, sky
    sdf = write(tmp_path, 'w.sdf', '<sdf version="1.10"><world name="w"><scene><background>0.8 0.85 0.9 1'
                '</background></scene></world></sdf>')
    assert sky.background_of(sdf) == (0.8, 0.85, 0.9)
    assert sky.background_of(write(tmp_path, 'm.sdf', '<sdf version="1.10"><model name="m"/></sdf>')) is None
    f = write(tmp_path, 'w.xml', '<mujoco>\n  <worldbody>\n  </worldbody>\n</mujoco>\n')
    mjcf_postprocess.process(f, sky=(0.1, 0.2, 0.3))
    mjcf_postprocess.process(f, sky=sky.background_of(sdf))
    skies = [t for t in ET.parse(f).getroot().find('asset') if t.get('type') == 'skybox']
    # drawn as Gazebo draws the background: gamma-encoded (0.8 ** (1 / 2.2) = 0.9035)
    assert len(skies) == 1 and skies[0].get('rgb1') == skies[0].get('rgb2') == '0.9035 0.9288 0.9532'


def test_mjcf_lights_follow_the_world_sdf(tmp_path):
    """MuJoCo drops point lights while a directional light (the headlight) is on: an SDF point light becomes a wide
    spot at ROOM_LIGHT_GAIN of its colour, the headlight only AMBIENT_GAIN x the SDF's ambient; exporting again changes nothing
    and a shell's own <sobits:mujoco> <visual> replaces the headlight."""
    from sobits_sim_worlds.export import mjcf_postprocess as mp
    sdf = write(tmp_path, 'w.sdf', '<sdf version="1.10"><world name="w"><scene><ambient>0.3 0.3 0.3 1</ambient></scene>'
                '<light name="sun" type="directional"><diffuse>0.8 0.8 0.8 1</diffuse></light>'
                '<light name="room" type="point"><diffuse>0.7 0.6 0.5 1</diffuse></light></world></sdf>')
    assert mp.lights_of(sdf) == ((0.3, 0.3, 0.3), {'room': ((0.7, 0.6, 0.5), (0.1, 0.1, 0.1))})
    f = write(tmp_path, 'w.xml', '<mujoco>\n  <compiler angle="radian"/>\n  <worldbody>\n'
              '    <light name="sun" directional="true" diffuse="0.8 0.8 0.8"/>\n'
              '    <light name="room" directional="false" diffuse="0.7 0.6 0.5"/>\n  </worldbody>\n</mujoco>\n')
    mp.process(f, lights=mp.lights_of(sdf))
    once = Path(f).read_text()
    mp.process(f, lights=mp.lights_of(sdf))
    assert Path(f).read_text() == once
    root = ET.parse(f).getroot()
    room, sun = root.find(".//light[@name='room']"), root.find(".//light[@name='sun']")
    assert (room.get('cutoff'), room.get('exponent'), room.get('diffuse')) == ('90', '0', '0.14 0.12 0.1')
    assert sun.get('diffuse') == '0.8 0.8 0.8' and sun.get('cutoff') is None
    head = root.findall('visual/headlight')
    assert len(head) == 1 and (head[0].get('ambient'), head[0].get('diffuse')) == ('0.45 0.45 0.45', '0 0 0')
    tuned = write(tmp_path, 't.sdf', '<sdf version="1.10" xmlns:sobits="%s"><world name="w"><sobits:mujoco><visual>'
                  '<headlight active="0"/></visual></sobits:mujoco></world></sdf>' % mp.MUJOCO_NS)
    mp.process(f, lights=mp.lights_of(tuned), mujoco=mp.mujoco_of(tuned))
    head = ET.parse(f).getroot().findall('visual/headlight')
    assert len(head) == 1 and head[0].get('active') == '0'
    if importlib.util.find_spec('mujoco'):
        import mujoco
        mujoco.MjModel.from_xml_path(str(f))


def test_world_mujoco_settings_default_to_the_robot_exports(tmp_path):
    """A world without <sobits:mujoco> gets multiccd off like every robot MJCF (a wide wheel scrubbed on the box
    floor with it on), a quarter of the SDF's physics step and elliptic cones at impratio 10 for grasps, its other options kept;
    a shell with the block keeps exactly its own settings (real2sim_infra, tuned on MuJoCo's defaults)."""
    from sobits_sim_worlds.export import mjcf_postprocess
    plain = write(tmp_path, 'p.sdf', '<sdf version="1.10"><world name="w"><physics name="4ms" type="ignored">'
                  '<max_step_size>0.004</max_step_size></physics></world></sdf>')
    tuned = write(tmp_path, 't.sdf', '<sdf version="1.10" xmlns:sobits="%s"><world name="w"><sobits:mujoco>'
                  '<option impratio="20"/></sobits:mujoco></world></sdf>' % mjcf_postprocess.MUJOCO_NS)
    f = write(tmp_path, 'w.xml', '<mujoco>\n  <compiler angle="radian"/>\n  <worldbody>\n  </worldbody>\n</mujoco>\n')
    mjcf_postprocess.process(f, mujoco=mjcf_postprocess.mujoco_of(plain))
    mjcf_postprocess.process(f, mujoco=mjcf_postprocess.mujoco_of(plain))
    option = ET.parse(f).getroot().find('option')
    flags = option.findall('flag')
    assert len(flags) == 1 and flags[0].get('multiccd') == 'disable'
    assert (option.get('timestep'), option.get('cone'), option.get('impratio')) == ('0.001', 'elliptic', '10')
    g = write(tmp_path, 'g.xml', '<mujoco>\n  <compiler angle="radian"/>\n  <option gravity="0 0 -9.8" impratio="1">\n'
              '  </option>\n  <worldbody>\n  </worldbody>\n</mujoco>\n')
    mjcf_postprocess.process(g, mujoco=mjcf_postprocess.mujoco_of(plain))
    kept = ET.parse(g).getroot().find('option')  # an exported world's gravity stays
    assert (kept.get('gravity'), kept.get('impratio'), kept.get('cone')) == ('0 0 -9.8', '10', 'elliptic')
    if importlib.util.find_spec('mujoco'):  # MJCF accepts it (a top-level <flag> is a schema violation)
        import mujoco
        mujoco.MjModel.from_xml_path(str(f))
    assert [tag for tag, _ in mjcf_postprocess.mujoco_of(tuned)] == ['option']


def test_a_floor_contact_gets_the_lower_friction_in_mujoco(tmp_path):
    """MuJoCo takes a pair's higher friction; the floor at priority 1 and a collider below its friction at priority 2
    give the lower one, as Gazebo and Isaac Sim do. Visual geoms are left alone; exporting again changes nothing."""
    from sobits_sim_worlds.export import mjcf_postprocess
    f = write(tmp_path, 'w.xml', '<mujoco>\n  <worldbody>\n'
              '    <geom name="ground_plane" type="box" friction="1 0.005 0.0001"/>\n'
              '    <geom name="caster" friction="0 0.005 0.0001" priority="1" condim="1"/>\n'
              '    <geom name="soap" friction="0.4"/>\n    <geom name="rubber" friction="1.5"/>\n'
              '    <geom name="wheel"/>\n    <geom name="look" contype="0" conaffinity="0" friction="0.2"/>\n'
              '  </worldbody>\n</mujoco>\n')
    mjcf_postprocess.process(f)
    once = Path(f).read_text()
    mjcf_postprocess.process(f)
    assert Path(f).read_text() == once
    got = {g.get('name'): g.get('priority') for g in ET.parse(f).getroot().iter('geom')}
    assert got == {'ground_plane': '1', 'caster': '2', 'soap': '2', 'rubber': None, 'wheel': None, 'look': None}


def test_the_mujoco_floor_is_an_infinite_plane(tmp_path):
    """sdf2mjcf's 1 cm floor box lets a falling can through; the floor becomes a plane at the box's top face, as in
    Gazebo and Isaac Sim, keeping its friction and priority. Exporting again changes nothing."""
    import mujoco
    from sobits_sim_worlds.export import mjcf_postprocess
    f = write(tmp_path, 'w.xml', '<mujoco><default><default class="unused"/></default><worldbody>'
              '<geom name="ground_plane" class="unused" type="box" group="3" '
              'size="10 10 0.005" friction="1 0.005 0.0001" pos="0 0 -0.005" quat="1 0 0 0"/>'
              '<body pos="0 0 1.2" euler="1.2 0 0"><freejoint/><geom type="cylinder" size="0.0335 0.0507" mass="0.35"/>'
              '</body></worldbody></mujoco>')
    mjcf_postprocess.process(f)
    once = Path(f).read_text()
    mjcf_postprocess.process(f)
    assert Path(f).read_text() == once
    g = next(g for g in ET.parse(f).getroot().iter('geom') if g.get('name') == 'ground_plane')
    assert (g.get('type'), g.get('pos'), g.get('size'), g.get('priority')) == ('plane', '0 0 0', '0 0 1', '1')
    assert g.get('friction') == '1 0.005 0.0001' and g.get('quat') is None
    m = mujoco.MjModel.from_xml_path(str(f))
    d = mujoco.MjData(m)
    d.qvel[3] = 3.0
    for _ in range(1000):
        mujoco.mj_step(m, d)
    assert d.qpos[2] > 0.0


def test_primitive_mjcf_below_the_floor_friction_wins_the_floor_contact():
    from sobits_sim_worlds.importers import primitive
    entry = {'shape': 'box', 'size': [0.1, 0.1, 0.1], 'mass': 0.1, 'rgba': [1, 0, 0, 1]}
    slick = ET.fromstring(primitive.model_mjcf('slick', dict(entry, friction=0.3))).find('.//geom[@name="collision"]')
    grippy = ET.fromstring(primitive.model_mjcf('grippy', dict(entry, friction=1.5))).find('.//geom[@name="collision"]')
    assert slick.get('priority') == '2' and grippy.get('priority') is None


def test_one_floor_friction():
    """world_common.xacro's floor_mu is the value the MJCF and USD post-processing and the converter caps assume."""
    import re
    from sobits_sim_worlds.export import mjcf_postprocess
    common = (Path(__file__).resolve().parents[1] / 'worlds' / 'include' / 'world_common.xacro').read_text()
    floor = float(re.search(r"floor_mu:=([0-9.]+)", common).group(1))
    script = (Path(__file__).resolve().parents[1] / 'scripts' / 'export_sim_formats.py').read_text()
    usd = (Path(mjcf_postprocess.__file__).parent / 'usd_postprocess.py').read_text()
    assert floor == mjcf_postprocess.FLOOR_MU
    assert float(re.search(r'^MAX_FRICTION = ([0-9.]+)', script, re.M).group(1)) == floor
    assert float(re.search(r'^FLOOR_MU = ([0-9.]+)', usd, re.M).group(1)) == floor

def test_the_physics_step_comes_from_the_sdf(tmp_path):
    """Gazebo's world step (world_common.xacro) is MuJoCo's timestep and Isaac Sim's steps/s; none for a model."""
    from sobits_sim_worlds.export.step import step_of
    common = (Path(__file__).resolve().parents[1] / 'worlds' / 'include' / 'world_common.xacro').read_text()
    assert '<max_step_size>' in common
    world = write(tmp_path, 'w.sdf', '<sdf version="1.10"><world name="w"><physics name="x" type="ignored">'
                  '<max_step_size>0.004</max_step_size></physics></world></sdf>')
    model = write(tmp_path, 'm.sdf', '<sdf version="1.10"><model name="m"/></sdf>')
    assert (step_of(world), step_of(model), step_of(tmp_path / 'missing.sdf')) == (0.004, None, None)
    if importlib.util.find_spec('pxr'):
        from pxr import Usd, UsdPhysics
        from sobits_sim_worlds.export import usd_postprocess
        stage = Usd.Stage.CreateInMemory()
        UsdPhysics.Scene.Define(stage, '/w/physics')
        assert usd_postprocess.physics_rate(stage, step_of(world)) == 250
        assert usd_postprocess.physics_rate(stage, step_of(world)) is None  # idempotent
        assert usd_postprocess.physics_rate(stage, None) is None


@pytest.mark.skipif(shutil.which('xacro') is None, reason='needs xacro')
def test_every_shell_has_the_same_sky():
    import subprocess
    shells = sorted((Path(__file__).resolve().parents[1] / 'worlds' / 'shells').glob('*.world.xacro'))
    skies = {ET.fromstring(subprocess.run(['xacro', str(s)], capture_output=True, text=True, check=True).stdout)
             .findtext('world/scene/background') for s in shells}
    assert skies == {'0.3 0.55 0.85 1'}


def test_doors_none_leaves_the_doors_out():
    """doors: none (rcw2026_hri) -> the shell has no door model; the default has both."""
    import subprocess
    from sobits_sim_worlds.worldgen import layout
    lay = layout.load('rcw2026_hri')
    assert lay.doors == 'none' and layout.variant(lay)[2] == 'rcjo2025_arena_infra_doors_none'
    for shell in ('rcjo2025_arena_infra', 'rcw2026_arena_infra'):
        path = Path(__file__).parent.parent / 'worlds' / 'shells' / (shell + '.world.xacro')
        expand = lambda *a: subprocess.run(['xacro', str(path), *a], capture_output=True, text=True, check=True).stdout
        assert expand().count('model://rcw26_door') == 2
        assert expand('doors:=none').count('model://rcw26_door') == 0
        assert expand('door_upper:=none').count('<name>arena_door_lower</name>') == 1
