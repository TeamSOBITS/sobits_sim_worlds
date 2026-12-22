"""What scripts/publish_sim_assets.py uploads from export/: an allowlist of worlds, public models and robots with a
provenance json; local leftovers (variants, generated scenes, backups, unregistered models) stay local.

  python3 -m pytest test/test_publish_sim_assets.py
"""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('huggingface_hub')
pytest.importorskip('yaml')

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('publish_sim_assets', ROOT / 'scripts' / 'publish_sim_assets.py')
pub = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pub)

PRIVATE = pub.layout.PRIVATE_WORLDS[0]
EXPORT = [
    # published
    'sdf/arena.sdf', 'sdf/arena_closed.sdf', 'usd/arena.usda', 'usd/arena_closed.usda',
    'mjcf/arena/arena.xml', 'mjcf/arena/assets/a.obj', 'mjcf/arena_closed/arena_closed.xml',
    'usd/materials/wood.png',
    'usd/models/cup/cup.usda', 'mjcf/models/cup/cup.xml',
    'robots/bot.json', 'usd/robots/bot/bot.usd', 'mjcf/robots/bot/bot.xml',
    'usd/end_effectors/cam/cam.usd', 'mjcf/end_effectors/cam/cam.xml',
    # kept local
    'mjcf/arena/scene_bot.xml', 'mjcf/arena_can/arena_can.xml', 'usd/arena_can.usda',
    'usd/models/unregistered/unregistered.usda', 'usd/materials/unused.png',
    'usd/end_effectors/other/other.usd',
    'usd/robots/bot_ee/bot_ee.usd', 'usd/robots/bot/bak_1/bot.usd', 'mjcf/robots/bot/bot.xml.bak_x',
    'sdf/%s.sdf' % PRIVATE, 'sdf/%s_closed.sdf' % PRIVATE, 'usd/%s.usda' % PRIVATE,
    'mjcf/%s/%s.xml' % (PRIVATE, PRIVATE), 'export.log', '_staging_x/x.usda',
    'simready/mug/mug.usda', 'simready/_src/0123/mug/LICENSE.txt',
    'toxsam/toxsam_mug/toxsam_mug.usda', 'toxsam/_files/0123/projects/a/Mug.glb',
]
PUBLISHED = EXPORT[:EXPORT.index('mjcf/arena/scene_bot.xml')]


@pytest.fixture
def export(tmp_path):
    for f in EXPORT:
        (tmp_path / f).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / f).write_text('x')
    (tmp_path / 'robots/bot.json').write_text('{"end_effectors": {"cam": []}}')  # other/ is not bot's
    (tmp_path / 'usd/arena.usda').write_text('asset inputs:file = @materials/wood.png@')  # used; unused.png is not
    return tmp_path


def select(export, **kw):
    allow, ignore = pub.upload_patterns(export, ['usd', 'mjcf'], models=['cup'], **kw)
    return pub.select_files(export, allow, ignore)


def test_upload_is_the_allowlist(export):
    assert select(export) == sorted(PUBLISHED)


def test_robot_filter(export):
    assert not [f for f in select(export, robots=[]) if 'bot' in f]


def test_public_models_follow_the_registry():
    assert pub.public_models({'a': {'visibility': 'public'}, 'b': {'visibility': 'private'}, 'c': None}) == ['a']


def test_new_files_need_review():
    assert pub.new_files(['a', 'README.md'], ['a', 'b', 'README.md', 'MANIFEST.json']) == {'b'}


def test_prune_spares_robots_modules_and_gazebo_models(export):
    files = select(export)
    remote = files + ['usd/old.usda', 'mjcf/models/gone/gone.xml', 'sdf/%s.sdf' % PRIVATE,
                      'usd/robots/old_bot/old_bot.usd', 'usd/end_effectors/old/old.usd', 'models/cup/model.sdf',
                      '.gitattributes']
    assert pub.stale_files(remote, files, ['usd', 'mjcf']) == sorted(
        ['usd/old.usda', 'mjcf/models/gone/gone.xml', 'sdf/%s.sdf' % PRIVATE])
