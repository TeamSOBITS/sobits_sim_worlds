"""randomization.world_reset_node: what each ResetSimulation scope does (a fake SceneResetter stands in for the
simulator), the robot-side helpers (moved with the node from sobits_vla_common), and the parameters.

  python3 -m pytest test/test_world_reset_node.py
"""
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sobits_sim_worlds.randomization import world_reset_node as wrn  # noqa: E402
from sobits_sim_worlds.randomization.resetter import ResetResult  # noqa: E402


def test_scope_action():
    assert [wrn.scope_action(s) for s in (0, 255, 2, 3, 6, 7)] == [wrn.FULL] * 6
    assert [wrn.scope_action(s) for s in (4, 5)] == [wrn.CLEAR] * 2
    assert [wrn.scope_action(s) for s in (1, 8, 16)] == [wrn.UNSUPPORTED] * 3


class TestWheelsStraight:
    """Swerve wheels count as straight at 0 or +-pi, the controller may flip them."""

    def test_zero_and_flipped(self):
        assert wrn.wheels_straight([0.0, 0.01, math.pi - 0.01, -math.pi + 0.02], 0.05)

    def test_offsets_seen_in_run3(self):
        assert not wrn.wheels_straight([-2.87, -2.87, -2.87, -2.87], 0.05)  # 0.27 rad off the axis
        assert not wrn.wheels_straight([0.0, 0.0, -1.57, 0.0], 0.05)  # one wheel sideways


def test_schema_has_no_presets():
    """The parameters of the old node minus active_preset, scene renamed task (no alias)."""
    keys = set(wrn._SCHEMA['world_reset'])
    assert 'task' in keys and not keys & {'scene', 'active_preset', 'presets'}
    assert wrn._SCHEMA['world_reset']['backend'].default == 'auto'


class FakeResetter:
    """Stands in for SceneResetter: counts resets and clears, answers ok or not."""
    instances = []

    def __init__(self, node, sim, scene, asset_root=None, callback_group=None, max_placement_tries=100):
        self.sim, self.scene, self.calls, self.ok = sim, scene, [], True
        FakeResetter.instances.append(self)

    def reset(self):
        self.calls.append('reset')
        return ResetResult(self.ok, 'Reset 2 model(s) of task {!r}.'.format(self.scene.name) if self.ok
                           else 'Failed to reset: box', models_reset=['robot', 'box'])

    def clear(self):
        self.calls.append('clear')
        return ResetResult(True, 'Removed 1 model(s).', models_reset=['box'])


@pytest.fixture
def node_factory(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('simulation_interfaces')
    from rclpy.parameter import Parameter
    task = tmp_path / 'demo_task.yaml'
    task.write_text('models: {robot: {pose: {x: 0, y: 0, z: 0}}, box: {uri: model://box, pose: {x: 1, y: 0, z: 0}}}\n')
    rclpy.init()
    made = []

    def make(sim_time=True, **params):
        overrides = [Parameter('world_reset.task', value=str(task)), Parameter('use_sim_time', value=sim_time),
                     Parameter('world_reset.settle_s', value=0.0)]
        overrides += [Parameter(k, value=v) for k, v in params.items()]
        FakeResetter.instances.clear()
        node = wrn.make_node(resetter_cls=FakeResetter, parameter_overrides=overrides)
        made.append(node)
        return node, FakeResetter.instances[-1]

    yield make
    for node in made:
        node.destroy_node()
    rclpy.shutdown()


def call(node, scope):
    from simulation_interfaces.srv import ResetSimulation
    return node._on_reset_simulation(ResetSimulation.Request(scope=scope), ResetSimulation.Response()).result


def test_each_scope(node_factory):
    from simulation_interfaces.msg import Result
    node, fake = node_factory()
    assert node.get_name() == 'world_reset_node' and fake.sim == 'auto' and fake.scene.name == 'demo_task'
    for scope in (2, 0, 255):  # STATE, DEFAULT, ALL: the full reset
        fake.calls.clear()
        res = call(node, scope)
        assert res.result == Result.RESULT_OK and fake.calls == ['reset']
        assert res.error_message == "Reset 2 model(s) of task 'demo_task'."
    fake.calls.clear()
    res = call(node, 4)  # SPAWNED: the task's objects removed
    assert res.result == Result.RESULT_OK and fake.calls == ['clear'] and 'Removed 1' in res.error_message
    fake.calls.clear()
    res = call(node, 1)  # TIME alone
    assert res.result == Result.RESULT_FEATURE_UNSUPPORTED and fake.calls == []
    fake.ok = False
    res = call(node, 2)
    assert res.result == Result.RESULT_OPERATION_FAILED and res.error_message == 'Failed to reset: box'


def test_without_sim_time_nothing_is_teleported(node_factory):
    from simulation_interfaces.msg import Result
    node, fake = node_factory(sim_time=False)
    res = call(node, 2)
    assert res.result == Result.RESULT_OK and fake.calls == [] and 'Sim disabled' in res.error_message
    assert call(node, 4).result == Result.RESULT_OK and fake.calls == []


def test_robot_part_is_optional_and_read(node_factory):
    """No reset_pose / straighten_wheels: the task only; given, a group gets its publisher."""
    node, _ = node_factory()
    assert node._pose_groups == [] and node._cmd_vel_pub is None
    node, _ = node_factory(**{'world_reset.reset_pose.groups': ['head'], 'world_reset.reset_pose.wait': False,
                              'world_reset.reset_pose.head.topic': '/r/head/joint_trajectory',
                              'world_reset.reset_pose.head.joints': ['pan', 'tilt'],
                              'world_reset.reset_pose.head.positions': [0.0, -0.6]})
    assert [(g['name'], g['joints'], g['positions']) for g in node._pose_groups] == [('head', ['pan', 'tilt'],
                                                                                      [0.0, -0.6])]
    assert node._send_reset_pose()  # published, no wait


def test_a_task_is_needed(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('simulation_interfaces')
    rclpy.init()
    try:
        with pytest.raises(RuntimeError, match='world_reset.task is unset'):
            wrn.make_node(resetter_cls=FakeResetter)
    finally:
        rclpy.shutdown()
