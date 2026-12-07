"""The converted config/scenes files (ADR 0003) reproduce the M0 reset baseline (test/reset_baseline/data, recorded
from sobits_vla_common.world_reset on the old world_reset_*.yaml) call for call with randomization.resetter.

  python3 -m pytest test/test_scene_baseline.py
"""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'test' / 'reset_baseline')]

from record_reset_baseline import record  # noqa: E402

from sobits_sim_worlds.randomization.resetter import WorldResetter  # noqa: E402
from sobits_sim_worlds.scene import spec  # noqa: E402

BASELINE = sorted((ROOT / 'test' / 'reset_baseline' / 'data').glob('world_reset_*.json'))


@pytest.mark.parametrize('data', BASELINE, ids=lambda p: p.stem)
def test_scene_reproduces_reset_baseline(data):
    want = json.loads(data.read_text())
    scene = spec.load(data.stem[len('world_reset_'):])
    got = record(WorldResetter, scene.resetter_scene(), want['seed'], want['resets'])
    assert got == want['presets']


def test_converted_scenes_keep_logger_baselines():
    """Every pose block of the old files is still found by model_pose (deploy_node reads robot / object z)."""
    assert spec.load('sobit_home_isaac_yubi').model_pose('can_simple', 'sobit_home')['y'] == pytest.approx(1.201)
    assert spec.load('sobit_home').model_pose('can_on_shelf', 'tomato_soup_can')['z'] == pytest.approx(1.0584)
