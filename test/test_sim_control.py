"""sim_control (ADR 0002): per-simulator profiles, and SceneClient's spawn-or-teleport / remove decisions against a
fake simulator (no ROS graph; the client's _call is replaced).

  python3 -m pytest test/test_sim_control.py
"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sobits_sim_worlds.sim_control import profiles  # noqa: E402


def test_profiles():
    gz, isaac, mj = (profiles.profile(s) for s in ('gz', 'isaac', 'mujoco'))
    assert gz.service('spawn_entity') == '/gzserver/spawn_entity'
    assert isaac.service('spawn_entity') == mj.service('/spawn_entity') == '/spawn_entity'
    assert profiles.profile('gz', prefix='/sim').service('get_entities') == '/sim/get_entities'
    assert (gz.entity('box'), isaac.entity('box'), isaac.entity('box', 'link')) == ('box', '/box', '/box/link')
    assert isaac.park_on_remove and not gz.park_on_remove and not mj.park_on_remove
    assert gz.taken_by_failure and not isaac.taken_by_failure
    with pytest.raises(ValueError, match='unknown simulator'):
        profiles.profile('webots')


def test_uris(tmp_path):
    assert profiles.model_name('model://trash_box/') == 'trash_box'
    assert profiles.model_name('/abs/x.usda') is None
    isaac = profiles.profile('isaac')
    assert isaac.resolve_uri('model://cup', tmp_path) == str(tmp_path / 'usd/models/cup/cup.usda')
    assert isaac.resolve_uri('/abs/x.usda', tmp_path) == '/abs/x.usda'
    assert profiles.profile('gz').resolve_uri('model://cup', tmp_path) == 'model://cup'
    usd = tmp_path / 'usd/models/cup/cup.usda'
    usd.parent.mkdir(parents=True)
    usd.write_text('def Xform "cup" {\n  def Xform "link" (\n    prepend apiSchemas = ["PhysicsRigidBodyAPI"]\n  )\n')
    assert isaac.moved_body('model://cup', tmp_path) == 'link'
    assert profiles.profile('gz').moved_body('model://cup', tmp_path) is None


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
            return m.SpawnEntity.Response(result=m.Result(result=m.Result.RESULT_OK), entity_name=entity)
        if name in ('set_entity_state', '/isaac_sim/set_robot_state'):
            root = '/' + req.entity.strip('/').split('/')[0] if self.sim == 'isaac' else req.entity
            if root not in self.entities:
                return m.SetEntityState.Response(result=m.Result(result=m.Result.RESULT_NOT_FOUND))
            self.entities[root] = req.state.pose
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


def client_for(sim, msgs):
    from sobits_sim_worlds.sim_control.scene_client import SceneClient
    fake = FakeSim(sim, msgs)
    client = SceneClient(Node(), sim, asset_root='/nonexistent')
    client._call = fake
    client._client = lambda *a: type('C', (), {'wait_for_service': lambda self, timeout_sec: False})()
    return client, fake


@pytest.mark.parametrize('sim', ['gz', 'isaac', 'mujoco'])
def test_spawn_twice_teleports(sim, msgs):
    client, fake = client_for(sim, msgs)
    assert client.spawn('box', 'model://trash_box', (1, 0, 0))
    assert client.spawn('box', 'model://trash_box', (2, 0, 0))
    entity = '/box' if sim == 'isaac' else 'box'
    assert list(fake.entities) == [entity] and fake.entities[entity].position.x == 2.0
    assert fake.calls[-1] == 'set_entity_state'


@pytest.mark.parametrize('sim', ['gz', 'isaac', 'mujoco'])
def test_remove(sim, msgs):
    client, fake = client_for(sim, msgs)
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
def test_registered_model_moves_as_an_object(sim, msgs):
    """A model left by an earlier run: registered, then moved through set_entity_state (never the robot service)."""
    client, fake = client_for(sim, msgs)
    fake.entities['/box' if sim == 'isaac' else 'box'] = None
    client.register('box', 'model://trash_box')
    assert client.set_pose('box', (1, 0, 0)) and fake.calls[-1] == 'set_entity_state'
    assert client.remove('gone_box') and client.remove('box')
