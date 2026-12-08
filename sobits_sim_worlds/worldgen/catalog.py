"""The objects the randomizers may place (config/object_catalog.yaml): for each model its category, and the radius
and bounding box scripts/measure_models.py measured. Categories are written there, never guessed from a name."""

from functools import lru_cache
from pathlib import Path

import yaml

from sobits_sim_worlds.assets.sdf_models import model_roots, model_sdf

FILE = Path(__file__).resolve().parents[2] / 'config' / 'object_catalog.yaml'
TODO = 'TODO'
# plural: singular, as the object lists of RoboCup@Home write them ("# Class fruits (fruit)"); tools is ours
CATEGORIES = {'drinks': 'drink', 'toys': 'toy', 'fruits': 'fruit', 'snacks': 'snack', 'dishes': 'dish', 'food': 'food',
              'cleaning_supplies': 'cleaning_supply', 'fabrics': 'fabric', 'tools': 'tool'}
HEADER = '''# Objects the randomizers may place (a task's random: block, GPSR tasks), one per line. The key is a model name
# (model://<name>) or a full uri (fuel://, primitive://, simready://, toxsam://): any object, not only the YCB set.
#   category  what the categories of a task's random: block select, written by hand (TODO = not decided, an error):
#             an object class of RoboCup@Home (github.com/RoboCupAtHome/Incheon2026 objects/objects.md): drinks, toys,
#             fruits, snacks, dishes, food, cleaning_supplies, fabrics; plus tools for the YCB tools, which RoboCup
#             has no class for (catalog.CATEGORIES).
#   radius    circle around the model origin that holds the object (m): two objects are clear of each other when
#             their centres are at least radius + radius apart
#   size      its bounding box x, y, z in the model frame (m); z is its height: it only goes on a surface with
#             that much clearance
#   label     what a GPSR command calls it (default: from the name, ycb_013_apple -> apple)
#   bottom    z of its lowest point when the model origin is not at its bottom (m)
# radius / size / bottom are measured: scripts/measure_models.py objects --write (keeps the categories).'''


@lru_cache(maxsize=None)
def _load(path):
    return yaml.safe_load(Path(path).read_text()) or {} if Path(path).is_file() else {}


def load(path=None):
    """{model name: {category, radius, size [x, y, z], bottom?}} (a copy)."""
    return {k: dict(v or {}) for k, v in _load(str(path or FILE)).items()}


def height(e):
    """How tall an entry's object is (the z of its size)."""
    return float((e.get('size') or [0.0, 0.0, 0.0])[2])


def name_of(uri):
    """The catalogue key of a uri: the model name of model://<name>, else the uri itself."""
    return uri[len('model://'):].strip('/') if uri.startswith('model://') else uri


def uri_of(key):
    """The uri of a catalogue key: a full uri as it is, else model://<key>."""
    return key if '://' in key else 'model://' + key


def entry(uri, path=None):
    return _load(str(path or FILE)).get(name_of(uri)) or {}


def uris(categories=None, max_height=None, path=None):
    """model:// uris of the catalogue, of the given categories and no taller than max_height."""
    allowed = set(categories) if categories else None
    return sorted(uri_of(n) for n, e in load(path).items()
                  if (allowed is None or e.get('category') in allowed)
                  and (max_height is None or height(e) <= max_height))


def categories(path=None):
    return sorted({e.get('category') for e in load(path).values()} - {None})


def discover_ycb_uris():
    """model:// uris of every ycb_* model folder in the model roots (what the catalogue has to list)."""
    found = set()
    for root in model_roots():
        if Path(root).is_dir():
            found |= {'model://' + d.name for d in Path(root).glob('ycb_*') if d.is_dir() and model_sdf(d)}
    return sorted(found)


def problems(path=None):
    """What is wrong with the catalogue: [(level, text)]."""
    out, entries = [], load(path)
    for name, e in entries.items():
        if e.get('category') in (None, '', TODO):
            out.append(('error', 'object_catalog: %s has no category' % name))
        elif e['category'] not in CATEGORIES:
            out.append(('error', 'object_catalog: %s has category %r; the categories are %s'
                        % (name, e['category'], ', '.join(CATEGORIES))))
        if not float(e.get('radius', 0.0)) > 0.0 or len(e.get('size') or []) != 3:
            out.append(('error', 'object_catalog: %s has no radius / size (scripts/measure_models.py objects --write)'
                        % name))
    for uri in discover_ycb_uris():
        if name_of(uri) not in entries:
            out.append(('error', 'object_catalog: %s is not listed (scripts/measure_models.py objects --write, '
                                 'then set its category)' % name_of(uri)))
    return out
