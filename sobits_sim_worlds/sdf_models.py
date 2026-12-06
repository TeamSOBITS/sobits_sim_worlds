"""Find Gazebo models and read the includes of a world, the same way for every tool.

World generation, human spawning, the export to USD / MJCF and the validators all need to turn an
include <uri> (model://<name> or a Fuel URL) into the model's SDF file. They use this module so that
a model Gazebo finds is found by all of them. Standard library only (plus ament_index_python when it
is importable): it runs in the ROS python, the IsaacLab venv and the sdf2mjcf venv.
"""
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from sobits_sim_worlds import fuel_models, sim_assets

# Packages whose models/ the worlds include, after this package's own.
OTHER_MODEL_PACKAGES = {
    'tmc_wrs_gz_worlds': 'tmc_wrs_gz/tmc_wrs_gz_worlds',  # source-tree location under src/
    'gz_human_sim': 'gz_human_sim',
}


def _package_models(package, source_dir):
    """models/ of an installed package, else of its source tree next to this one."""
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
        try:
            return Path(get_package_share_directory(package)) / 'models'
        except PackageNotFoundError:
            pass
    except ImportError:
        pass
    return sim_assets.PKG.parent / source_dir / 'models'


def model_roots(own_share=None):
    """Directories that hold model folders, in lookup order, existing ones only, without duplicates.

    This package's models/ (of own_share if given, else of this source tree), then tmc_wrs_gz_worlds
    and gz_human_sim, then the entries of GZ_SIM_RESOURCE_PATH.
    """
    roots = [Path(own_share) / 'models' if own_share else sim_assets.MODELS_DIR]
    roots += [_package_models(p, d) for p, d in OTHER_MODEL_PACKAGES.items()]
    roots += [Path(e).expanduser() for e in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep)
              if e and '$' not in e]
    return list(dict.fromkeys(r.resolve() for r in roots if r.is_dir()))


def model_sdf(model_dir):
    """SDF file of a model folder: the newest-version one model.config declares (as Gazebo picks it),
    else model.sdf, model-1_4.sdf, the first model*.sdf. None if there is none."""
    model_dir = Path(model_dir)
    try:
        declared = [(tuple(int(n) for n in re.findall(r'\d+', tag.get('version', ''))), model_dir / tag.text.strip())
                    for tag in ET.parse(model_dir / 'model.config').getroot().iter('sdf') if tag.text]
        declared = [d for d in declared if d[1].is_file()]
        if declared:
            return max(declared, key=lambda d: d[0])[1]
    except (ET.ParseError, OSError):
        pass
    for name in ('model.sdf', 'model-1_4.sdf'):
        if (model_dir / name).is_file():
            return model_dir / name
    return next(iter(sorted(model_dir.glob('model*.sdf'))), None)


def resolve_uri(uri, roots=None, download=True):
    """SDF file of an include <uri>: model://<path> from the model roots, a Fuel URL from the Fuel cache
    (downloaded when missing, if download). Raises RuntimeError naming what was checked."""
    uri = (uri or '').strip()
    if fuel_models.is_fuel(uri):
        folder = fuel_models.local_dir(uri, download=download)
        sdf = model_sdf(folder) if folder else None
        if sdf is None:
            raise RuntimeError(f'Fuel model {uri} is not in the Fuel cache {fuel_models.cache_root()}')
        return sdf
    if not uri.startswith('model://'):
        raise RuntimeError(f'Unsupported model URI: {uri}')
    relative = uri[len('model://'):].strip('/')
    checked = [Path(r) / relative for r in (model_roots() if roots is None else roots)]
    for folder in checked:
        sdf = model_sdf(folder)
        if sdf is not None:
            return sdf
    raise RuntimeError(f'No model SDF was found for {uri}. Checked:\n  - '
                       + '\n  - '.join(str(p) for p in checked))


def parse_pose(text):
    """<pose> text as 6 floats (missing values are 0)."""
    pose = [float(v) for v in (text or '').split()]
    return pose + [0.0] * (6 - len(pose))


def world_includes(world_path):
    """The <include>s of a world file: [{name, uri, pose (6 floats), static (None if unset), elem}]."""
    world = ET.parse(world_path).getroot().find('world')
    if world is None:
        raise RuntimeError(f'World tag was not found in: {world_path}')
    out = []
    for inc in world.findall('include'):
        static = inc.findtext('static')
        out.append({
            'name': inc.findtext('name'),
            'uri': (inc.findtext('uri') or '').strip(),
            'pose': parse_pose(inc.findtext('pose', default='')),
            'static': None if static is None else static.strip().lower() in ('true', '1'),
            'elem': inc,
        })
    return out
