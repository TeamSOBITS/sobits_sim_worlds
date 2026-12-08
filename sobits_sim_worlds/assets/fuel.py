"""Gazebo Fuel models included by URL (https://fuel.gazebosim.org/1.0/<owner>/models/<name>[/<version>]), or by the
short form fuel://<owner>/<name>[/<version>], or by the name config/model_assets.yaml registers them under:
a world layout writes model://fuel_<name> (its entry there has source: fuel and the uri), and url() gives Gazebo
the Fuel URL.

Gazebo downloads and caches such includes itself; the tools here (converters, world generation, human
spawning) only understand model://, so they go through this module: local_dir() returns the model's
folder in the Fuel cache (downloading it with `gz fuel download` when missing), and localize() points
the Fuel includes of an SDF to local copies for sdf2usd / sdf2mjcf.

Cache: $GZ_FUEL_CACHE_PATH, else ~/.gz/fuel (<cache>/<host>/<owner>/models/<name>/<version>/,
owner and name lower-case, as gz-fuel-tools stores them).
"""
import os
import re
import subprocess
from functools import lru_cache
from pathlib import Path
from urllib.parse import unquote

FUEL_URL = re.compile(r'^https?://(?P<host>[^/]+)/(?P<api>[^/]+)/(?P<owner>[^/]+)/models/'
                      r'(?P<name>[^/]+)(?:/(?P<version>\d+|tip))?/?$')


SCHEME = 'fuel://'
REGISTRY = Path(__file__).resolve().parents[2] / 'config' / 'model_assets.yaml'
FUEL_SERVER = 'https://fuel.gazebosim.org/1.0'
SHORT = re.compile(r'^fuel://(?P<owner>[^/]+)/(?P<name>[^/]+?)(?:/(?P<version>\d+|tip))?/?$')


@lru_cache(maxsize=None)
def _registered(path):
    """{model name: Fuel uri} of the model registry entries with source: fuel and a uri."""
    import yaml
    entries = yaml.safe_load(Path(path).read_text()) or {} if Path(path).is_file() else {}
    return {name: e['uri'] for name, e in entries.items() if (e or {}).get('source') == 'fuel' and (e or {}).get('uri')}


def registered(name):
    """The Fuel uri config/model_assets.yaml registers a model name with (fuel_fridge -> fuel://OpenRobotics/Fridge),
    else None."""
    return _registered(str(REGISTRY)).get(name)


def url(uri):
    """The Fuel model URL of uri: fuel://<owner>/<name>[/<version>] expanded on fuel.gazebosim.org, model://<name>
    of a model registered as a Fuel model looked up, a URL (or anything else) as it is."""
    uri = (uri or '').strip()
    if uri.startswith('model://'):
        uri = registered(uri[len('model://'):].strip('/')) or uri
    m = SHORT.match(uri)
    if m is None:
        return uri
    return '%s/%s/models/%s%s' % (FUEL_SERVER, m['owner'], m['name'], '/' + m['version'] if m['version'] else '')


def is_fuel(uri):
    return bool(FUEL_URL.match(url(uri)))


def model_name(uri):
    """Name a Fuel model is exported under (USD / MJCF, <fmt>/models/<name>/) and registered with in
    config/model_assets.yaml: fuel_<model name>, lower-case, runs of other characters as _ (Cafe table ->
    fuel_cafe_table)."""
    m = FUEL_URL.match(url(uri))
    if m is None:
        raise ValueError(f'not a Fuel model URL: {uri}')
    return 'fuel_' + re.sub(r'[^a-z0-9]+', '_', unquote(m['name']).lower()).strip('_')


def local_model(uri, staging_dir, download=True):
    """Folder of a local copy of a Fuel model (in staging_dir) whose file URIs point into the Fuel cache, for the
    converters (sdf2usd / sdf2mjcf have no Fuel support)."""
    return _localized_copy(local_dir(uri, download), staging_dir)


def cache_root():
    return Path(os.environ.get('GZ_FUEL_CACHE_PATH') or Path.home() / '.gz' / 'fuel')


def _cached(m):
    base = cache_root() / m['host'] / m['owner'].lower() / 'models' / unquote(m['name']).lower()
    versions = sorted((p for p in base.glob('*') if p.is_dir() and p.name.isdigit()), key=lambda p: int(p.name))
    if m['version'] and m['version'] != 'tip':
        want = base / m['version']
        return want if want.is_dir() else None
    return versions[-1] if versions else None


def local_dir(uri, download=True):
    """Folder of a Fuel model in the local cache; downloads it first if missing (and download)."""
    uri = url(uri)
    m = FUEL_URL.match(uri)
    if m is None:
        raise ValueError(f'not a Fuel model URL: {uri}')
    path = _cached(m)
    if path is None and download:
        subprocess.run(['gz', 'fuel', 'download', '-u', uri.strip()], check=True,
                       stdout=subprocess.DEVNULL, timeout=600)
        path = _cached(m)
    if path is None:
        raise RuntimeError(f'Fuel model not in the cache {cache_root()}: {uri}')
    return path


FUEL_FILE = re.compile(r'^https?://(?P<host>[^/]+)/[^/]+/(?P<owner>[^/]+)/models/(?P<name>[^/]+)/'
                       r'(?P<version>\d+)/files/(?P<rel>.+)$')
URI = re.compile(r'(<uri>\s*)([^<]*?)(\s*</uri>)')
FILE_REF = re.compile(r'(<(uri|filename|\w+_map)>\s*)([^<]*?)(\s*</\2>)')  # meshes, textures, PBR maps


def _file_path(uri, model_dir):
    """Local path for a file URI inside a cached Fuel model, None to keep the URI as it is.

    gz fuel download rewrites the model's own model://<name>/... URIs to Fuel file URLs; older models
    keep model://<name>/... or a path relative to the model folder.
    """
    m = FUEL_FILE.match(uri)
    if m:
        return (cache_root() / m['host'] / unquote(m['owner']).lower() / 'models' / unquote(m['name']).lower()
                / m['version'] / unquote(m['rel']))
    if uri.startswith('model://'):
        name, _, rel = uri[len('model://'):].partition('/')
        return model_dir / rel if name.lower() == model_dir.parent.name else None
    if uri and '://' not in uri and not uri.startswith('/'):
        return model_dir / uri
    return None


def _localized_copy(model_dir, staging):
    """Copy of a cached Fuel model's SDF files under staging, every file URI made an absolute path."""
    dst = Path(staging) / f'{model_dir.parent.name}-{model_dir.name}'.replace(' ', '_')
    dst.mkdir(parents=True, exist_ok=True)
    for src in model_dir.iterdir():
        if src.suffix == '.sdf' or src.name == 'model.config':
            text = src.read_text(errors='replace')
            if src.suffix == '.sdf':
                text = FILE_REF.sub(lambda m: m[1] + str(_file_path(m[3], model_dir) or m[3]) + m[4], text)
            (dst / src.name).write_text(text)
    return dst


def localize(sdf_text, staging_dir, download=True):
    """SDF text with each Fuel <include><uri> replaced by a local copy of the model, for tools without
    Fuel support (sdf2usd, sdf2mjcf): the copies go to staging_dir, with their mesh and texture URIs
    pointing into the Fuel cache. Returns (text, [Fuel URLs localized]).
    """
    done = []

    def repl(m):
        if not is_fuel(m[2]):
            return m[0]
        done.append(m[2].strip())
        return m[1] + str(_localized_copy(local_dir(m[2], download), staging_dir)) + m[3]

    text = URI.sub(repl, sdf_text)
    return text, done
