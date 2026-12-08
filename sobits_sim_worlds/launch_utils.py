import os
import re
import shlex
import tempfile

from ament_index_python.packages import get_package_share_directory

from sobits_sim_worlds.assets.sdf_models import model_roots


# Short aliases for worlds that do NOT live in sobits_sim_worlds/worlds.
# Each maps to (package_name, relative_path_under_share).
EXTERNAL_WORLDS = {
    'wrs':         ('tmc_wrs_gz_worlds',      'worlds/wrs2020.world.xacro'),
    'small_house': ('aws_small_house_world',  'worlds/small_house.world'),
}


WORLD_EXTS = ('.world.xacro', '.world', '.sdf')


def is_true(value):
    """A launch argument as a bool: true, 1, yes (any case) are true."""
    return str(value).strip().lower() in ('true', '1', 'yes')


def parse_xacro_args(text):
    """{name: value} of space-separated name:=value items (the world_args launch argument)."""
    out = {}
    for item in shlex.split(text or ''):
        name, sep, value = item.partition(':=')
        if not sep or not name:
            raise RuntimeError(f"world_args: expected name:=value, got '{item}'")
        out[name] = value
    return out


def _worlds_dir():
    return os.path.join(get_package_share_directory('sobits_sim_worlds'), 'worlds')


def world_stem(path):
    """Name of a world file without directory and world extension."""
    base = os.path.basename(path)
    for ext in WORLD_EXTS:
        if base.endswith(ext):
            return base[:-len(ext)]
    return base


def resolve_world_path(world, worlds_dir=None):
    """Turn a `world` argument into an absolute world-file path.

    Accepts an absolute path, an EXTERNAL_WORLDS alias, or a bare name /
    filename under worlds_dir (default: the installed sobits_sim_worlds/worlds;
    bare names try '.world.xacro', then '.world', then '.sdf'). An unknown name
    is an error (a typo must not silently load the empty world).
    """
    if os.path.isabs(world):
        return world

    if world in EXTERNAL_WORLDS:
        package, relative = EXTERNAL_WORLDS[world]
        return os.path.join(get_package_share_directory(package), relative)

    worlds_dir = str(worlds_dir or _worlds_dir())
    filenames = [world] if world.endswith(WORLD_EXTS) else [world + ext for ext in WORLD_EXTS]
    for filename in filenames:
        candidate = os.path.join(worlds_dir, filename)
        if os.path.exists(candidate):
            return candidate

    raise FileNotFoundError(
        f"world '{world}' is neither a world of sobits_sim_worlds "
        f"({', '.join(known_worlds(worlds_dir))}) nor {', '.join(sorted(EXTERNAL_WORLDS))}")


def known_worlds(worlds_dir=None):
    """Bare names of the worlds under worlds_dir (default: the installed sobits_sim_worlds/worlds)."""
    worlds_dir = str(worlds_dir or _worlds_dir())
    return sorted({world_stem(f) for f in os.listdir(worlds_dir)  # exists: a symlink install keeps dangling links
                   if f.endswith(WORLD_EXTS) and os.path.exists(os.path.join(worlds_dir, f))})


def world_names(worlds_dir=None):
    """Bare names of every world: the layouts (config/worlds, ADR 0006) and the world files under worlds_dir."""
    from sobits_sim_worlds.worldgen import layout
    return sorted(set(layout.names()) | set(known_worlds(worlds_dir)))


def layout_name(world):
    """The world layout a world argument names (a bare name or <name>.world.xacro; or a layout file, returned as its
    path), else None."""
    if world and world.endswith(('.yaml', '.yml')) and os.path.isfile(world):
        return world
    if not world or os.path.isabs(world) or world in EXTERNAL_WORLDS:
        return None
    from sobits_sim_worlds.worldgen import layout
    name = world_stem(world)
    return name if layout.exists(name) else None


def gz_world_file(world, closed=False, xacro_args=None, task=''):
    """The SDF file gzserver loads for a world argument: a layout composed (shell + includes, ADR 0006; the layout's
    own closed: wins over closed), else the world file resolved and its xacro expanded (expand_world). task
    (a task of config/tasks, <package>/<task> or a task file) adds that task's objects to a layout."""
    name = layout_name(world)
    if name is None:
        if task:
            raise RuntimeError("task '%s' needs a world layout (config/worlds); '%s' is a world file" % (task, world))
        return expand_world(resolve_world_path(world), {'closed': 'true' if closed else 'false', **(xacro_args or {})})
    from sobits_sim_worlds.worldgen import layout
    lay = layout.load(name, args=xacro_args)  # world_args pick the layout's ${name} models too
    if task:
        from sobits_sim_worlds.scene import spec
        spec.add_to_world(lay, task)
    text = layout.compose_sdf(lay, layout.variant(lay, closed)[0], xacro_args)
    return _write_generated(os.path.basename(name).split('.')[0], text)


def gz_world_name(path):
    """Read the <world name='...'> attribute from an SDF/xacro world file.

    Regex rather than an XML parse: every shipped world declares the name as a
    literal, so this works on unexpanded xacro too. Falls back to 'default',
    which is what Gazebo itself uses.
    """
    try:
        with open(path) as f:
            m = re.search(r"<world\s+name=['\"]([^'\"]+)['\"]", f.read())
    except OSError:
        return 'default'
    return m.group(1) if m else 'default'


def expand_world(path, xacro_args=None):
    """Run xacro on a world file and return the path to the expanded SDF (a generated file, see is_generated).

    gz sim parses its world file as raw SDF and never runs xacro, so unexpanded <xacro:*> elements would be skipped
    with only a warning and any macro-generated <model> would silently never spawn. xacro_args is forwarded as
    name:=value; xacro ignores args a world does not declare. A file without xacro passes through unchanged; a
    xacro failure raises RuntimeError with xacro's message.
    """
    try:
        with open(path) as f:
            if 'xacro' not in f.read():
                return path
    except OSError:
        return path
    from sobits_sim_worlds.worldgen import xacro_expand
    return _write_generated(os.path.basename(path).split('.')[0], xacro_expand.expand(path, xacro_args))


GENERATED_PREFIX = 'sobits_world_'


def _write_generated(name, text):
    """Write a generated world SDF to the temp dir. It is not deleted on close: the gz server and GUI open it
    independently, the GUI possibly after this returns; the launch removes it at shutdown (cleanup_on_shutdown)."""
    with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', prefix='%s%s_' % (GENERATED_PREFIX, name),
                                     delete=False) as tmp:
        tmp.write(text)
    return tmp.name


def is_generated(path):
    """Whether path is a world file this module generated (a temp file to remove after the launch)."""
    return (os.path.dirname(os.path.abspath(path)) == os.path.abspath(tempfile.gettempdir())
            and os.path.basename(path).startswith(GENERATED_PREFIX))


def cleanup_on_shutdown(*paths):
    """Launch actions that remove the generated world files among paths (is_generated) when the launch shuts down;
    [] when there are none."""
    paths = [p for p in paths if p and is_generated(p)]
    if not paths:
        return []
    from launch.actions import OpaqueFunction, RegisterEventHandler
    from launch.event_handlers import OnShutdown

    def remove(context):
        for p in paths:
            try:
                os.unlink(p)
            except FileNotFoundError:
                pass
        return []
    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove)]))]


def build_gz_resource_path(package_share):
    """GZ_SIM_RESOURCE_PATH for a world of this package: sdf_models.model_roots() of the installed share."""
    return os.pathsep.join(str(p) for p in model_roots(package_share))
