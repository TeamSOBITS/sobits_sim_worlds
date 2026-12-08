"""A layout's world for one simulator, composed from an asset root (ADR 0006): the launches and the export use this.

  compose.world('mjcf', layout.load('rcw2026_arena'), closed=False, root='export')
      -> export/mjcf/rcw2026_arena/rcw2026_arena.xml

The root holds the exported shells (<fmt>/shells/, assets.layout.shell_file) and models (<fmt>/models/); the world is
written where a full world export was (assets.layout.world_file), so everything that reads the export keeps working.
SDF needs no export: the shell xacro is expanded from the package (layout.compose_sdf), or with sdf_export the
exported shell under root is used (a download without ROS / xacro).
"""
import os
from pathlib import Path

from sobits_sim_worlds.assets import fuel, layout as assets
from sobits_sim_worlds.worldgen import layout


def shell_path(fmt, lay, closed, root):
    """The exported shell file a layout's world needs (it may not exist)."""
    return Path(root) / assets.shell_file(fmt, layout.variant(lay, closed)[2])


def world(fmt, lay, closed=False, root=None, xacro_args=None, out=None, sdf_export=False):
    """Write the composed world of fmt ('sdf', 'usd' or 'mjcf'); returns its path (default: assets.world_file
    under root). Raises FileNotFoundError when the shell of usd / mjcf (or sdf with sdf_export) is not under root."""
    if not isinstance(lay, layout.Layout):
        lay = layout.load(lay)
    closed, tag, _ = layout.variant(lay, closed)
    root = Path(root or assets.EXPORT_DIR)
    out = Path(out) if out else root / assets.world_file(fmt, tag)
    out.parent.mkdir(parents=True, exist_ok=True)
    # written next to out (relative asset paths stay right) and renamed into place: parallel launches (evaluation
    # workers) compose the same world at once, and a reader must never see a half-written file
    tmp = out.with_name('.%s.%d.tmp%s' % (out.stem, os.getpid(), out.suffix))
    try:
        shell = shell_path(fmt, lay, closed, root)
        if fmt != 'sdf' or sdf_export:
            if not shell.is_file():
                raise FileNotFoundError('shell of world %s not exported: %s (export_sim_formats.py --worlds %s, or '
                                        'download_sim_assets)' % (tag, shell, lay.name))
        if fmt == 'sdf':
            text = shell.read_text() if sdf_export else None
            tmp.write_text(layout.compose_sdf(lay, closed, xacro_args, shell=text))
        else:
            models_dir = root / fmt / 'models'
            if fmt == 'usd':
                from sobits_sim_worlds.worldgen import usd_world
                usd_world.compose(lay, shell, tmp, models_dir=models_dir)
            elif fmt == 'mjcf':
                from sobits_sim_worlds.mujoco import world as mworld
                mworld.compose(lay, shell, tmp, models_dir=models_dir)
            else:
                raise ValueError('unknown format %r' % fmt)
        os.replace(tmp, out)
    finally:
        if tmp.exists():
            tmp.unlink()
    return out


def model_name(uri):
    """Name of the exported model (<fmt>/models/<name>/) a layout uri places: model://<name>, or fuel_<name> for a
    Fuel URL (fuel.model_name); None for simready:// and toxsam:// (built on demand)."""
    if uri.startswith('model://'):
        return uri[len('model://'):].strip('/').split('/')[0]
    if fuel.is_fuel(uri):
        return fuel.model_name(uri)
    return None


def model_uris(lays):
    """Names of the exported models the layouts place (model:// and Fuel; simready:// and toxsam:// are built on
    demand)."""
    return sorted({n for lay in lays for n in (model_name(m['uri']) for m in lay.models) if n})


def fuel_uris(lays):
    """{exported name: Fuel URL} of the Fuel models the layouts place (written model://fuel_<name>, fuel:// or as
    the URL)."""
    return {fuel.model_name(m['uri']): fuel.url(m['uri']) for lay in lays for m in lay.models if fuel.is_fuel(m['uri'])}


def missing_models(fmt, names, root):
    """Of names, the models without an export of fmt under root."""
    return [n for n in names if not os.path.isfile(Path(root) / assets.model_file(fmt, n))]
