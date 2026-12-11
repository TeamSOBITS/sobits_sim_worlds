"""sim_control (ADR 0002): per-simulator profiles, and SceneClient's spawn-or-teleport / remove decisions against a
fake simulator (no ROS graph; the client's _call is replaced).

  python3 -m pytest test/test_sim_control.py
"""
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sobits_sim_worlds.sim_control import profiles  # noqa: E402


def test_profiles():
    gz, isaac, mj = (profiles.profile(s) for s in ('gz', 'isaac', 'mujoco'))
    assert gz.service('spawn_entity') == '/gzserver/spawn_entity'
    assert isaac.service('spawn_entity') == '/spawn_entity'
    assert mj.service('/spawn_entity') == '/mujoco_sim_server/spawn_entity'
    assert profiles.profile('gz', prefix='/sim').service('get_entities') == '/sim/get_entities'
    assert (gz.entity('box'), isaac.entity('box'), isaac.entity('box', 'link')) == ('box', '/box', '/box/link')
    assert isaac.park_on_remove and not gz.park_on_remove and not mj.park_on_remove
    assert gz.taken_by_failure and not isaac.taken_by_failure
    assert gz.native_set_pose and not isaac.native_set_pose and not mj.native_set_pose
    assert profiles.profile('gz', prefix='/sim').native_set_pose
    with pytest.raises(ValueError, match='unknown simulator'):
        profiles.profile('webots')


def test_detect_names_the_one_running_simulator():
    assert profiles.detect(['/gzserver/get_entity_state', '/rosout/get_parameters']) == 'gz'
    assert profiles.detect(['/get_entity_state', '/isaac_sim/set_robot_state']) == 'isaac'
    assert profiles.detect(['/mujoco_sim_server/get_entity_state']) == 'mujoco'
    assert profiles.detect([]) is None
    assert profiles.detect(['/gzserver/get_entity_state', '/mujoco_sim_server/get_entity_state']) is None


def test_auto_client_finds_the_simulator_on_first_use(msgs):
    from sobits_sim_worlds.sim_control import scene_client

    class GraphNode(Node):
        def get_service_names_and_types(self):
            return [('/mujoco_sim_server/get_entity_state', ['simulation_interfaces/srv/GetEntityState'])]

    client = scene_client.SceneClient(GraphNode())
    assert client.sim == 'mujoco' and client.profile.service('spawn_entity') == '/mujoco_sim_server/spawn_entity'
    class EmptyGraph(Node):
        def get_service_names_and_types(self):
            return []

    nothing = scene_client.SceneClient(EmptyGraph(), detect_timeout_s=0.0)
    with pytest.raises(RuntimeError, match='no simulator found'):
        nothing.profile


def test_uris(tmp_path):
    assert profiles.model_name('model://trash_box/') == 'trash_box'
    assert profiles.model_name('/abs/x.usda') is None
    isaac = profiles.profile('isaac')
    assert isaac.resolve_uri('model://cup', tmp_path) == str(tmp_path / 'usd/models/cup/cup.usda')
    assert isaac.resolve_uri('/abs/x.usda', tmp_path) == '/abs/x.usda'
    assert profiles.profile('gz').resolve_uri('model://cup', tmp_path) == 'model://cup'
    for sim in ('gz', 'isaac', 'mujoco'):  # relative path: a file under the asset root
        assert profiles.profile(sim).resolve_uri('_staging/cup.usda', tmp_path) == str(tmp_path / '_staging/cup.usda')
    assert isaac.resolve_uri('~/x.usda', tmp_path) == '~/x.usda' and not profiles.is_relative_path('file://x')
    usd = tmp_path / 'usd/models/cup/cup.usda'
    usd.parent.mkdir(parents=True)
    usd.write_text('def Xform "cup" {\n  def Xform "link" (\n    prepend apiSchemas = ["PhysicsRigidBodyAPI"]\n  )\n')
    assert isaac.moved_body('model://cup', tmp_path) == 'link'
    assert profiles.profile('gz').moved_body('model://cup', tmp_path) is None


def test_mujoco_spawns_a_free_copy_of_the_exported_model(tmp_path):
    """model:// -> <root>/mujoco_spawn/<m>.xml: a free joint added (static export), asset files absolute; a model
    with its own joints (articulated furniture) stays anchored."""
    mj = profiles.profile('mujoco')
    cup = tmp_path / 'mjcf/models/cup/cup.xml'
    cup.parent.mkdir(parents=True)
    cup.write_text('<mujoco><compiler meshdir="assets"/><asset><mesh name="m" file="cup.obj"/></asset><worldbody>'
                   '<body name="link" pos="0 0 0.1"><geom type="mesh" mesh="m"/></body></worldbody></mujoco>')
    out = mj.resolve_uri('model://cup', tmp_path)
    assert out == str(tmp_path / 'mujoco_spawn/cup.xml')
    text = Path(out).read_text()
    assert '<freejoint' in text and str(tmp_path / 'mjcf/models/cup/assets/cup.obj') in text
    door = tmp_path / 'mjcf/models/door/door.xml'
    door.parent.mkdir(parents=True)
    door.write_text('<mujoco><worldbody><body name="frame"><body name="leaf"><joint name="hinge"/>'
                    '<geom type="box" size="0.4 0.02 1"/></body></body></worldbody></mujoco>')
    assert '<freejoint' not in Path(mj.resolve_uri('model://door', tmp_path)).read_text()
    fixed = mj.resolve_uri('model://cup', tmp_path, static=True)  # a static spawn: no free joint, a copy of its own
    assert fixed == str(tmp_path / 'mujoco_spawn/cup_static.xml') and '<freejoint' not in Path(fixed).read_text()
    box = tmp_path / 'mjcf/models/box/box.xml'
    box.parent.mkdir(parents=True)
    box.write_text('<mujoco><worldbody><body name="b"><freejoint name="j"/><geom type="box" size="0.1 0.1 0.1"/>'
                   '</body></worldbody></mujoco>')
    assert '<freejoint' not in Path(mj.resolve_uri('model://box', tmp_path, static=True)).read_text()


# ---------------------------------------------------------------- SceneClient against a fake simulator

class FakeSim:
    """Answers the client's calls like a simulator of the given profile."""

    def __init__(self, sim, msgs):
        self.sim, self.m = sim, msgs
        self.entities = {}   # entity id -> pose
        self.calls = []

    def __call__(self, srv_type, name, req, timeout_s=None):
        m = self.m
        self.calls.append(name)
        if name == 'get_entities':
            return m.GetEntities.Response(entities=list(self.entities), result=m.Result(result=m.Result.RESULT_OK))
        if name == 'spawn_entity':
            entity = '/' + req.name if self.sim == 'isaac' else req.name
            if entity in self.entities:
                code = m.Result.RESULT_OPERATION_FAILED if self.sim == 'gz' else m.SpawnResult.NAME_NOT_UNIQUE
                return m.SpawnEntity.Response(result=m.Result(result=code))
            self.entities[entity] = req.initial_pose.pose
            self.spawned = req
            return m.SpawnEntity.Response(result=m.Result(result=m.Result.RESULT_OK), entity_name=entity)
        if name in ('set_entity_state', '/isaac_sim/set_robot_state'):
            self.moved = req.entity
            root = '/' + req.entity.strip('/').split('/')[0] if self.sim == 'isaac' else req.entity
            if root not in self.entities:
                return m.SetEntityState.Response(result=m.Result(result=m.Result.RESULT_NOT_FOUND))
            self.entities[root] = req.state.pose
            return m.SetEntityState.Response(result=m.Result(result=m.Result.RESULT_OK))
        if name == 'get_entity_state':
            from simulation_interfaces.srv import GetEntityState
            self.requested = req.entity
            root = '/' + req.entity.strip('/').split('/')[0] if self.sim == 'isaac' else req.entity
            if root not in self.entities:
                return GetEntityState.Response(result=m.Result(result=m.Result.RESULT_NOT_FOUND))
            res = GetEntityState.Response(result=m.Result(result=m.Result.RESULT_OK))
            res.state.pose = self.entities[root] or res.state.pose
            res.state.twist.linear.x = 0.5
            return res
        if name == 'get_entity_bounds':
            from simulation_interfaces.msg import Bounds
            from simulation_interfaces.srv import GetEntityBounds
            from geometry_msgs.msg import Vector3
            self.requested = req.entity
            res = GetEntityBounds.Response(result=m.Result(result=m.Result.RESULT_OK))
            res.bounds.type = Bounds.TYPE_BOX
            res.bounds.points = [Vector3(x=0.0, y=0.0, z=0.0), Vector3(x=1.0, y=2.0, z=3.0)]
            return res
        if name == 'set_simulation_state':
            self.state = req.state.state
            return m.SetEntityState.Response(result=m.Result(result=m.Result.RESULT_OK))
        if name == 'delete_entity':
            if self.entities.pop(req.entity, None) is None:
                code = m.Result.RESULT_OPERATION_FAILED if self.sim == 'gz' else m.Result.RESULT_NOT_FOUND
                return m.DeleteEntity.Response(result=m.Result(result=code))
            return m.DeleteEntity.Response(result=m.Result(result=m.Result.RESULT_OK))
        raise AssertionError(name)


class Logger:
    def error(self, msg):
        self.last = msg

    info = error


class Node:
    def get_logger(self):
        return Logger()


@pytest.fixture
def msgs():
    pytest.importorskip('simulation_interfaces')
    from types import SimpleNamespace

    from simulation_interfaces.msg import Result, SpawnResult
    from simulation_interfaces.srv import DeleteEntity, GetEntities, SetEntityState, SpawnEntity
    return SimpleNamespace(Result=Result, SpawnResult=SpawnResult, DeleteEntity=DeleteEntity,
                           GetEntities=GetEntities, SetEntityState=SetEntityState, SpawnEntity=SpawnEntity)


MOVE = {'gz': 'gz_set_pose', 'isaac': 'set_entity_state', 'mujoco': 'set_entity_state'}


class FakeGzNative:
    """sim_control.gz_native against the fake simulator: Gazebo's /world/<world>/set_pose."""

    def __init__(self, fake, msgs):
        self.fake, self.m = fake, msgs

    def world(self):
        return 'arena'

    def set_pose(self, name, pose, world_name=None):
        from sobits_sim_worlds.sim_control.scene_client import to_pose
        self.fake.calls.append('gz_set_pose')
        if name not in self.fake.entities:
            return False
        self.fake.entities[name] = to_pose(pose)
        return True


def asset_root_with(*models):
    """An asset root with exported MJCF models (mujoco resolves model:// to a spawnable file)."""
    import tempfile
    root = Path(tempfile.mkdtemp())
    for m in models:
        f = root / 'mjcf/models' / m / (m + '.xml')
        f.parent.mkdir(parents=True)
        f.write_text('<mujoco><worldbody><body name="link"><geom type="box" size="0.1 0.1 0.1"/></body>'
                     '</worldbody></mujoco>')
    return str(root)


def client_for(sim, msgs, monkeypatch):
    from sobits_sim_worlds.sim_control import scene_client
    fake = FakeSim(sim, msgs)
    monkeypatch.setattr(scene_client, 'gz_native', FakeGzNative(fake, msgs))
    root = asset_root_with('trash_box', 'can') if sim == 'mujoco' else '/nonexistent'
    client = scene_client.SceneClient(Node(), sim, asset_root=root)
    client._call = fake
    client._client = lambda *a: type('C', (), {'wait_for_service': lambda self, timeout_sec: False})()
    return client, fake


@pytest.mark.parametrize('sim', ['gz', 'isaac', 'mujoco'])
def test_spawn_twice_teleports(sim, msgs, monkeypatch):
    client, fake = client_for(sim, msgs, monkeypatch)
    assert client.spawn('box', 'model://trash_box', (1, 0, 0))
    assert client.spawn('box', 'model://trash_box', (2, 0, 0))
    entity = '/box' if sim == 'isaac' else 'box'
    assert list(fake.entities) == [entity] and fake.entities[entity].position.x == 2.0
    assert fake.calls[-1] == MOVE[sim]


@pytest.mark.parametrize('sim', ['gz', 'isaac', 'mujoco'])
def test_remove(sim, msgs, monkeypatch):
    client, fake = client_for(sim, msgs, monkeypatch)
    client.spawn('box', 'model://trash_box', (1, 0, 0))
    assert client.remove('box')
    if sim == 'isaac':  # parked, not deleted; the next spawn teleports it back without a spawn call
        assert fake.entities['/box'].position.x == profiles.PARK_X
        n = len(fake.calls)
        assert client.spawn('box', 'model://trash_box', (3, 0, 0))
        assert fake.calls[n:] == ['set_entity_state'] and fake.entities['/box'].position.x == 3.0
    else:
        assert fake.entities == {}
    assert client.remove('never_spawned')


@pytest.mark.parametrize('sim', ['gz', 'isaac', 'mujoco'])
def test_registered_model_moves_as_an_object(sim, msgs, monkeypatch):
    """A model left by an earlier run: registered, then moved as an object (never through the robot service)."""
    client, fake = client_for(sim, msgs, monkeypatch)
    fake.entities['/box' if sim == 'isaac' else 'box'] = None
    client.register('box', 'model://trash_box')
    assert client.set_pose('box', (1, 0, 0)) and fake.calls[-1] == MOVE[sim]
    assert client.remove('gone_box') and client.remove('box')


def test_set_paused(msgs, monkeypatch):
    from simulation_interfaces.msg import SimulationState
    client, fake = client_for('gz', msgs, monkeypatch)
    assert client.set_paused(True) and fake.state == SimulationState.STATE_PAUSED
    assert client.set_paused(False) and fake.state == SimulationState.STATE_PLAYING


def test_gz_spawn_from_string(msgs, monkeypatch):
    client, fake = client_for('gz', msgs, monkeypatch)
    sent = []
    inner = client._call
    client._call = lambda t, n, req, timeout_s=None: (sent.append(req), inner(t, n, req, timeout_s))[1]
    assert client.spawn('box', '', (0, 0, 0), resource_string='<sdf version="1.10"/>')
    assert sent[0].resource_string.startswith('<sdf') and sent[0].uri == ''


def test_alias_isaac_articulation_body(msgs, monkeypatch):
    """Explicit ids: state on the body (never the robot service, even when it is up), bounds / exists on the path."""
    client, fake = client_for('isaac', msgs, monkeypatch)
    client._client = lambda *a: type('C', (), {'wait_for_service': lambda self, timeout_sec: True})()
    fake.entities['/sobit_light'] = None
    client.alias('robot_body', '/sobit_light', '/sobit_light/Geometry/base_footprint')
    assert client.set_pose('robot_body', (1, 2, 0))
    assert fake.calls[-1] == 'set_entity_state' and fake.moved == '/sobit_light/Geometry/base_footprint'
    assert client.get_pose('robot_body')[:2] == (1.0, 2.0) and fake.requested == '/sobit_light/Geometry/base_footprint'
    assert client.get_twist('robot_body')[0] == (0.5, 0.0, 0.0)
    assert client.get_bounds('robot_body') == ((0.0, 0.0, 0.0), (1.0, 2.0, 3.0)) and fake.requested == '/sobit_light'
    assert client.exists('robot_body') and not client.exists('nothing')


@pytest.mark.parametrize('sim', ['gz', 'mujoco'])
def test_alias_spawn_name(sim, msgs, monkeypatch):
    """An aliased object spawns under its path's name ('/can' -> 'can'), then teleports through the profile route."""
    client, fake = client_for(sim, msgs, monkeypatch)
    client.alias('obj', '/can' if sim == 'mujoco' else 'can')
    assert client.spawn('obj', 'model://can', (1, 0, 0)) and 'can' in fake.entities
    assert client.exists('obj')  # mujoco lists 'can' for the alias '/can'
    if sim == 'gz':  # gz moves address the model name
        assert client.spawn('obj', 'model://can', (2, 0, 0)) and fake.calls[-1] == 'gz_set_pose'


@pytest.mark.parametrize('sim', ['gz', 'isaac', 'mujoco'])
def test_a_task_model_replaces_world_furniture(sim, msgs, monkeypatch):
    """delete_world_model deletes the furniture by its simulator id (Isaac: /<world>/<name>); a spawn of the name is
    then a new entity, not a move of the furniture."""
    from geometry_msgs.msg import Pose
    client, fake = client_for(sim, msgs, monkeypatch)
    bin_id = '/arena/kitchen_trashbin' if sim == 'isaac' else 'kitchen_trashbin'
    fake.entities.update({'/arena': Pose(), bin_id: Pose()} if sim == 'isaac' else {bin_id: Pose()})
    assert client.delete_world_model('kitchen_trashbin') and bin_id not in fake.entities
    assert client.spawn('kitchen_trashbin', '/abs/bin.xml', (1, 0, 0)) and fake.calls[-1] == 'spawn_entity'
    assert fake.spawned.name == 'kitchen_trashbin'
    assert not client.delete_world_model('nothing')


def test_gazebo_spawns_static_through_its_sdf(msgs, monkeypatch, tmp_path):
    """static: Gazebo gets the model's SDF with <static>true</static> as resource_string (a model:// uri)."""
    from sobits_sim_worlds.worldgen import runtime
    sdf = tmp_path / 'model.sdf'
    sdf.write_text('<sdf version="1.10"><model name="chair"><link name="l"/></model></sdf>')
    monkeypatch.setattr(runtime, 'resolve_uri', lambda uri: sdf)
    client, fake = client_for('gz', msgs, monkeypatch)
    assert client.spawn('c', 'model://chair', (1, 0, 0), static=True)
    assert '<static>true</static>' in fake.spawned.resource_string and fake.spawned.uri == ''
    assert client.spawn('d', 'model://chair', (1, 0, 0)) and fake.spawned.uri == 'model://chair'  # as its SDF says
    sdf.write_text('<sdf version="1.10"><model name="chair"><static>true</static><link name="l"/></model></sdf>')
    assert client.spawn('e', 'model://chair', (1, 0, 0)) and '<static>false</static>' in fake.spawned.resource_string


def test_isaac_finds_the_models_of_the_world_file(msgs, monkeypatch):
    """Isaac Sim lists a world file's models by path (/<world>/<model>): a plain name reaches them, a spawn of one
    moves it instead of adding a second object, and other simulators are unchanged."""
    client, fake = client_for('isaac', msgs, monkeypatch)
    fake.entities.update({'/arena': None, '/arena/long_table': None, '/arena/living_room_shelf': None,
                          '/arena/random_ycb_013_apple_1': None, '/sobit_home': None, '/sobit_home/base_link': None,
                          '/other/base_link': None})
    assert client.world_models()['long_table'] == '/arena/long_table'
    assert 'base_link' not in client.world_models()  # under two parents: not a name to guess
    assert client.get_pose('long_table') is not None and fake.requested == '/arena/long_table'
    assert client.get_pose('living_room#shelf') is not None and fake.requested == '/arena/living_room_shelf'
    n = len(fake.entities)
    assert client.spawn('random_ycb_013_apple_1', 'model://ycb_013_apple', (1, 0, 0))
    assert len(fake.entities) == n and fake.moved.startswith('/arena/random_ycb_013_apple_1')
    assert client.spawn('new_one', 'model://ycb_013_apple', (1, 0, 0)) and '/new_one' in fake.entities
    assert client_for('gz', msgs, monkeypatch)[0].world_models() == {}


class FakePoseClient:
    def __init__(self, sim):
        self.profile = profiles.profile(sim)
        self.registered, self.read = {}, []

    def register(self, name, uri):
        self.registered[name] = uri

    def get_pose(self, name):
        self.read.append(name)
        return (1.0, 2.0, 3.0, 0.0, 0.0, 0.7071068, 0.7071068) if name != 'gone' else None


class SubNode(Node):
    def __init__(self):
        self.topics = []

    def create_subscription(self, msg_type, topic, cb, depth, callback_group=None):
        self.topics.append((topic, cb))
        return topic


@pytest.mark.parametrize('sim', ['gz', 'isaac', 'mujoco'])
def test_scene_poses_read_models_and_robots_the_same_way(sim):
    pytest.importorskip('nav_msgs')
    from types import SimpleNamespace

    from sobits_sim_worlds.sim_control.scene_poses import ScenePoses
    node, client = SubNode(), FakePoseClient(sim)
    poses = ScenePoses(node, uris={'cup': 'model://cup'}, robots=('sobit_home',), client=client)
    cup = poses('cup')
    assert client.registered == {'cup': 'model://cup'} and poses('gone') is None
    assert cup['x'] == 1.0 and abs(cup['yaw'] - math.pi / 2) < 1e-6 and abs(cup['roll']) < 1e-9
    if sim == 'gz':  # no ground-truth topic: the robot is an entity like any other
        assert node.topics == [] and poses('sobit_home')['z'] == 3.0
        return
    topic, cb = node.topics[0]
    assert topic == '/sobit_home/%s/ground_truth' % sim and poses('sobit_home') is None
    p = SimpleNamespace(x=4.0, y=5.0, z=0.0)
    o = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    cb(SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(position=p, orientation=o))))
    assert poses('sobit_home')['x'] == 4.0 and 'sobit_home' not in client.read
