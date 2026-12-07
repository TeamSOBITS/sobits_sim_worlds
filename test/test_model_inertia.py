"""assets.model_inertia: checks of the Gazebo models' <inertial> and inertials computed from collisions."""
import textwrap

import numpy as np
import pytest

from sobits_sim_worlds.assets import mass_properties as mp
from sobits_sim_worlds.assets import model_inertia as mi

SDF = textwrap.dedent('''\
    <?xml version="1.0"?>
    <sdf version="1.11">
      <model name="thing">
        <!-- kept comment -->
        <link name="body">
          <pose>0 0 0 0 0 0</pose>
          <inertial>
            <mass>2.0</mass>
          </inertial>
          <collision name="c">
            <pose>0 0 0.3 0 0 0</pose>
            <geometry><box><size>0.2 0.4 0.6</size></box></geometry>
          </collision>
        </link>
        <link name="handle">
          <inertial>
            <mass>0.05</mass>
            <inertia><ixx>1e-4</ixx><iyy>1e-4</iyy><izz>1e-4</izz></inertia>
          </inertial>
          <collision name="c">
            <geometry><cylinder><radius>0.012</radius><length>0.1</length></cylinder></geometry>
          </collision>
        </link>
        <link name="anchor">
          <inertial><mass>1</mass></inertial>
        </link>
        <joint name="a" type="fixed"><parent>world</parent><child>anchor</child></joint>
      </model>
    </sdf>
    ''')


def box_inertia(m, a, b, c):
    return np.diag([m * (b * b + c * c), m * (a * a + c * c), m * (a * a + b * b)]) / 12


@pytest.mark.parametrize('xml, expected', [
    ('<cylinder><radius>0.1</radius><length>0.4</length></cylinder>',
     lambda m: np.diag([m * (3 * 0.01 + 0.16) / 12] * 2 + [m * 0.01 / 2])),
    ('<sphere><radius>0.1</radius></sphere>', lambda m: np.eye(3) * 0.4 * m * 0.01),
])
def test_primitives_match_formulas(xml, expected):
    import xml.etree.ElementTree as ET
    tri, _ = mi.geometry(ET.fromstring('<geometry>%s</geometry>' % xml), '.')
    assert mp.is_closed(tri)
    np.testing.assert_allclose(mp.mesh_properties(tri, 3.0).inertia, expected(3.0), rtol=0.01, atol=1e-9)


def test_problems_and_fix(tmp_path):
    path = tmp_path / 'thing' / 'model.sdf'
    path.parent.mkdir()
    path.write_text(SDF)
    found = mi.model_problems(path)
    assert [(n, lvl) for n, lvl, _ in found] == [('body', 'error'), ('handle', 'error'), ('handle', 'warning')]
    assert found[0][2] == 'mass 2 kg without <inertia> (sdformat: 1 kg m^2 on every axis)'
    text, done = mi.fixed_text(path)
    assert [n for n, _ in done] == ['body', 'handle']
    assert '<!-- kept comment -->' in text and '<pose>0 0 0.3 0 0 0</pose>' in text
    path.write_text(text)
    assert mi.model_problems(path) == []
    props, _ = mi.authored(mi.links(path)[2][0][0])
    np.testing.assert_allclose(props.com, [0, 0, 0.3], atol=1e-9)
    np.testing.assert_allclose(props.inertia, box_inertia(2.0, 0.2, 0.4, 0.6), rtol=1e-5)


def test_static_models_are_skipped(tmp_path):
    path = tmp_path / 'thing' / 'model.sdf'
    path.parent.mkdir()
    path.write_text(mi.set_static(SDF))
    assert '<static>true</static>' in path.read_text()
    assert mi.model_problems(path) == []
    assert mi.set_static(path.read_text()) == path.read_text()
