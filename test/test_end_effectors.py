"""end_effectors.py: composing exported end effectors onto a robot (MJCF tree, USD text, flange maths)."""
import json
import math
import xml.etree.ElementTree as ET

import pytest
import yaml

from sobits_sim_worlds import end_effectors as ee
from sobits_sim_worlds.geometry import quat_from_rpy

ROBOT_XML = """<mujoco><compiler angle="radian"/><worldbody><body name="base"><freejoint name="root"/>
<body name="wrist"><joint name="w"/><geom size="0.01"/></body></body></worldbody>
<actuator><position joint="w" name="w"/></actuator></mujoco>"""
EE_XML = """<mujoco><compiler angle="radian"/><asset><mesh name="m" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset>
<worldbody><body name="cmc" pos="0 0 0.5"><joint name="root" type="free"/><body name="finger"><joint name="f"/>
<geom type="mesh" mesh="m"/></body></body></worldbody><actuator><position joint="f" name="f"/></actuator></mujoco>"""
FLANGE = {'parent': 'wrist', 'joint': 'cmc_joint', 'xyz': [0.0, 0.1, 0.0], 'rpy': [0.0, math.pi / 2, 0.0],
          'adapters': [], 'asset': 'end_effectors/hand_left/hand.usd'}


def test_compose_mjcf(tmp_path):
    (tmp_path / 'r.xml').write_text(ROBOT_XML)
    (tmp_path / 'e.xml').write_text(EE_XML)
    out = ee.compose_mjcf(str(tmp_path / 'r.xml'), [(str(tmp_path / 'e.xml'), FLANGE)], str(tmp_path / 'o.xml'))
    root = ET.parse(out).getroot()
    cmc = root.find(".//body[@name='wrist']/body[@name='cmc']")
    assert cmc is not None and cmc.find('joint') is None
    assert [float(v) for v in cmc.get('pos').split()] == [0.0, 0.1, 0.0]
    assert [a.get('name') for a in root.find('actuator')] == ['w', 'f']
    assert root.find("asset/mesh[@name='m']") is not None
    assert len(root.find('contact').findall('exclude')) == 6  # C(4, 2) body pairs


KEY_ROBOT_XML = """<mujoco><worldbody><body name="base"><freejoint name="root"/>
<body name="wl"><joint name="a"/><geom size="0.01"/></body><body name="wr"><joint name="b"/><geom size="0.01"/></body>
</body></worldbody><actuator><position joint="a" name="a"/><position joint="b" name="b"/></actuator>
<keyframe><key name="home" qpos="0 0 0.3 1 0 0 0 0.1 0.2" ctrl="0.1 0.2"/></keyframe></mujoco>"""
KEY_EE_XML = EE_XML.replace('</mujoco>', '<keyframe><key name="home" qpos="0 0 0.5 1 0 0 0 0.7" ctrl="0.7"/></keyframe></mujoco>')


def test_compose_mjcf_keyframe(tmp_path):
    """The hand's joints sit after the wrist in qpos order: the keyframe is rebuilt by joint, the hand's ctrl appended."""
    (tmp_path / 'r.xml').write_text(KEY_ROBOT_XML)
    (tmp_path / 'e.xml').write_text(KEY_EE_XML)
    out = ee.compose_mjcf(str(tmp_path / 'r.xml'), [(str(tmp_path / 'e.xml'), dict(FLANGE, parent='wl'))],
                          str(tmp_path / 'o.xml'))
    keys = ET.parse(out).getroot().find('keyframe').findall('key')
    assert [k.get('name') for k in keys] == ['home']
    assert [float(v) for v in keys[0].get('qpos').split()] == [0, 0, 0.3, 1, 0, 0, 0, 0.1, 0.7, 0.2]
    assert [float(v) for v in keys[0].get('ctrl').split()] == [0.1, 0.2, 0.7]


def test_usd_matrix_round_trip():
    for rpy in ([0.3, -0.2, 1.1], [0.0, math.pi / 2, 0.0], [math.pi, 0.0, 0.0]):
        t, q = (0.1, -0.2, 0.3), quat_from_rpy(*rpy)
        text = ee._usd_matrix(t, q)
        rows = [[float(v) for v in r.strip(' ()').split(',')] for r in text.strip('( )').split('), (')]
        t2, q2 = ee._pose_from_usd_matrix(rows)
        assert max(abs(a - b) for a, b in zip(t, t2)) < 1e-9
        assert abs(abs(sum(a * b for a, b in zip(q, q2))) - 1) < 1e-9


def _manifest(path, **kw):
    path.with_suffix('.manifest.json').write_text(json.dumps(kw))


def test_compose_usd(tmp_path):
    ctrl = {'/**/controller_manager': {'ros__parameters': {'update_rate': 100, 'arm': {'type': 'jtc'}}},
            '/**/arm': {'ros__parameters': {'joints': ['w']}}}
    (tmp_path / 'r.usd').write_text('')
    (tmp_path / 'r_ros2_control.yaml').write_text(yaml.safe_dump(ctrl))
    _manifest(tmp_path / 'r.usd', default_prim='/r', links={'wrist': '/r/Geometry/base/wrist'},
              controller_yaml='r_ros2_control.yaml', controller_config_nodes=['/r/ROS2_Control/ControlManager'])
    hand = tmp_path / 'hand'
    hand.mkdir()
    (hand / 'h.usd').write_text('')
    (hand / 'h_ros2_control.yaml').write_text(yaml.safe_dump({
        '/**/controller_manager': {'ros__parameters': {'hand': {'type': 'jtc'}}},
        '/**/hand': {'ros__parameters': {'joints': ['f']}}}))
    _manifest(hand / 'h.usd', default_prim='/h', links={'cmc': '/h/Geometry/world/cmc'},
              articulation_root='/h/Geometry/world/cmc',
              articulation_root_in_file=[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0.5, 1]],
              control_graphs=['/h/ROS2_Control'], namespaced_nodes=['/h/ROS2_Camera_c/Helper'],
              controller_yaml='h_ros2_control.yaml')
    (tmp_path / 'c').mkdir()
    out = ee.compose_usd(str(tmp_path / 'r.usd'), [(str(hand / 'h.usd'), 'hand_left', FLANGE)],
                         str(tmp_path / 'c' / 'r.usda'), 'bot')
    text = open(out).read()
    assert 'prepend references = @../r.usd@' in text and '@../hand/h.usd@</h>' in text
    assert 'def Xform "hand_left"' in text and 'delete apiSchemas' in text and 'active = false' in text
    assert 'inputs:nodeNamespace = "bot"' in text and 'inputs:controllerConfig = "r_ros2_control.yaml"' in text
    assert 'rel physics:body1 = </r/Geometry/base/wrist/hand_left/Geometry/world/cmc>' in text
    merged = yaml.safe_load((tmp_path / 'c' / 'r_ros2_control.yaml').read_text())
    assert merged['/**/hand']['ros__parameters']['joints'] == ['f']
    assert set(merged['/**/controller_manager']['ros__parameters']) == {'update_rate', 'arm', 'hand'}


def test_compose_missing_flange(tmp_path):
    (tmp_path / 'mjcf' / 'robots' / 'r').mkdir(parents=True)
    _manifest(tmp_path / 'mjcf' / 'robots' / 'r' / 'r.xml', mounts={})
    assert ee.compose(str(tmp_path), 'mjcf', 'r', {'hand_left': 'none'}, 'r').endswith('r.xml')
    with pytest.raises(RuntimeError, match='no en02_op on hand_left'):
        ee.compose(str(tmp_path), 'mjcf', 'r', {'hand_left': 'en02_op'}, 'r')


def test_compose_usd_sensor(tmp_path):
    """A sensor module of Xforms only: referenced at flange * inverse(root_in_file), no joint, no controllers."""
    (tmp_path / 'r.usd').write_text('')
    (tmp_path / 'r_ros2_control.yaml').write_text(yaml.safe_dump({'/**/controller_manager': {'ros__parameters': {}}}))
    _manifest(tmp_path / 'r.usd', default_prim='/r', links={'tilt': '/r/Geometry/base/tilt'},
              controller_yaml='r_ros2_control.yaml', controller_config_nodes=[])
    cam = tmp_path / 'orbbec_head_camera'
    cam.mkdir()
    (cam / 'c.usd').write_text('')
    _manifest(cam / 'c.usd', default_prim='/c', links={}, articulation_root=None, articulation_root_in_file=None,
              control_graphs=[], namespaced_nodes=['/c/ROS2_Camera_head_camera/HelperRGB'], controller_yaml='c_ros2_control.yaml')
    flange = {'parent': 'tilt', 'joint': 'j', 'xyz': [0.05, 0, 0.06], 'rpy': [0, 0, 0], 'asset': 'x/orbbec_head_camera/c.usd',
              'root_in_file': {'xyz': [0.05, 0, 0.06], 'rpy': [0, 0, 0]}}
    (tmp_path / 'o').mkdir()
    text = open(ee.compose_usd(str(tmp_path / 'r.usd'), [(str(cam / 'c.usd'), 'head_camera', flange)],
                               str(tmp_path / 'o' / 'r.usda'), 'bot')).read()
    assert 'def Xform "head_camera"' in text and '@../orbbec_head_camera/c.usd@</c>' in text
    assert 'inputs:nodeNamespace = "bot"' in text
    assert 'PhysicsFixedJoint' not in text and 'delete apiSchemas' not in text
    assert 'xformOp:transform = ( (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1) )' in text


def test_ee_file_from_asset_dir():
    f = {'asset': 'end_effectors/realsense_head_camera/sobit_home_head_camera_realsense.usd'}
    assert ee.ee_file('/a', 'mjcf', f).as_posix() == \
        '/a/mjcf/end_effectors/realsense_head_camera/sobit_home_head_camera_realsense.xml'
