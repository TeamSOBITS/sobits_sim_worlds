"""Random objects on the furniture of a world: the random: block of a task (ADR 0003), expanded into task
models that stand on furniture surfaces (random_world.launch.py, a world reset, GPSR tasks).

  random:
    count: 15                # an int, or [lo, hi] drawn per expansion (default 15)
    seed: 3                  # optional: the same objects every time
    prefix: random           # entity names <prefix>_01, <prefix>_02, ... (default random)
    categories: [food]       # optional: categories of config/object_catalog.yaml (catalog.CATEGORIES); default all
    edge_margin: 0.05        # defaults of every surface (m)
    gap: 0.01
    max_height: 1.6          # default surfaces only: none higher than this above the floor (world z, m)
    surfaces:                # optional; default: every surface of every model of the world (default_surfaces)
      - {model: "living_room#long_table", surface: top, edge_margin: 0.08, categories: [food], weight: 2.0,
         max_objects: 4}

What can be placed is config/object_catalog.yaml (category, radius, bounding box); where is config/model_surfaces.yaml
(the surfaces of each furniture model, in the model frame; a model marked objects: false is only used when a
surface list names it). An object goes on a surface its bounding box fits on, no taller than the clearance above the
surface; its centre keeps max(edge_margin, radius) from the edges (a 1 cm strip is always left); objects keep
radius + radius + gap apart (randomization.clearance, the rule of the world reset too); a full surface hands over to
another. expand() gives task model entries {name, uri, on_surface: {model, surface}, pose: {x, y, z, yaw}}, the pose
measured from the surface centre (geometry.to_frame), so the objects follow moved furniture; task_text() the YAML
text of a task that holds them."""

import argparse
import json
import math
import random
import re
from pathlib import Path

from sobits_sim_worlds.assets.sdf_models import world_includes
from sobits_sim_worlds.geometry import to_frame
from sobits_sim_worlds.randomization import clearance
from sobits_sim_worlds.worldgen import catalog, surfaces

DEFAULT_PREFIX = "random"
DEFAULT_COUNT = 15
DROP = 0.005         # objects start this far above the surface and settle on it (m)
GAP = 0.01           # free space kept between two objects, on top of their radii (m)
EDGE_MARGIN = 0.05   # kept free along the edges of a surface (m)
MAX_HEIGHT = 1.6     # default surfaces higher than this above the floor are left out (m)
MAX_TRIES = 200      # draws for one object before giving up
NEAR_BELOW, NEAR_ABOVE = 0.05, 0.3  # a fixed model blocks a surface when its z is this close to it (m)
RANDOM_KEYS = {"count", "seed", "prefix", "categories", "edge_margin", "gap", "max_height", "surfaces"}
SURFACE_KEYS = {"model", "surface", "edge_margin", "gap", "categories", "weight", "max_objects"}


def rect_half_extents(size_x, size_y, yaw):
    """Half sizes of the axis-aligned bounding box of a size_x x size_y rectangle turned by yaw."""
    cos_yaw = abs(math.cos(yaw))
    sin_yaw = abs(math.sin(yaw))
    return (
        0.5 * (size_x * cos_yaw + size_y * sin_yaw),
        0.5 * (size_x * sin_yaw + size_y * cos_yaw),
    )


def _layout_of(world):
    """The Layout a world argument names (a layout name or a layout file), else None."""
    from sobits_sim_worlds.worldgen import layout

    path = Path(str(world))
    if path.suffix in (".yaml", ".yml") or not path.suffix:
        return layout.load(str(world)) if layout.exists(str(world)) else None
    return None


def world_models(world):
    """{model name: {uri, pose}} of a world: a layout (name or file), or a world SDF file (its includes)."""
    lay = _layout_of(world)
    if lay is not None:
        return {m["name"]: {"uri": m["uri"], "pose": m["pose"]} for m in lay.models}
    return {inc["name"]: {"uri": inc["uri"], "pose": inc["pose"]}
            for inc in world_includes(world) if inc["name"] and inc["uri"]}


def _number(value, low=0.0):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and value >= low


def _category_problems(cats):
    if cats is None:
        return []
    if not isinstance(cats, list):
        return ["categories must be a list (the categories are: %s)" % ", ".join(sorted(catalog.CATEGORIES))]
    return ["unknown category %r (the categories are: %s)" % (c, ", ".join(sorted(catalog.CATEGORIES)))
            for c in cats if c not in catalog.CATEGORIES]


def _count_problems(count):
    if isinstance(count, int) and not isinstance(count, bool):
        return [] if count >= 0 else ["count must be >= 0, not %d" % count]
    if (isinstance(count, list) and len(count) == 2 and all(isinstance(c, int) and not isinstance(c, bool)
                                                           for c in count) and 0 <= count[0] <= count[1]):
        return []
    return ["count must be an int or [lo, hi] with 0 <= lo <= hi, not %r" % (count,)]


def random_problems(block, lay):
    """What is wrong with a random: block for the world layout lay (texts): unknown keys, unknown categories, a
    surface entry naming a model the world does not have or a surface that model does not have."""
    if not isinstance(block, dict):
        return ["random: must be a mapping (keys: %s)" % ", ".join(sorted(RANDOM_KEYS))]
    out = ["unknown key %r (keys: %s)" % (k, ", ".join(sorted(RANDOM_KEYS))) for k in sorted(set(block) - RANDOM_KEYS)]
    if "count" in block:
        out += _count_problems(block["count"])
    if block.get("seed") is not None and not (isinstance(block["seed"], int) and not isinstance(block["seed"], bool)):
        out.append("seed must be an int, not %r" % (block["seed"],))
    if "prefix" in block and not (isinstance(block["prefix"], str) and block["prefix"]):
        out.append("prefix must be a name, not %r" % (block["prefix"],))
    out += ["%s must be a number >= 0, not %r" % (k, block[k]) for k in ("edge_margin", "gap", "max_height")
            if k in block and not _number(block[k])]
    out += _category_problems(block.get("categories"))
    entries = block.get("surfaces")
    if entries is None:
        return out
    if not isinstance(entries, list):
        return out + ["surfaces must be a list of {model, surface, ...}"]
    models = {m["name"]: m for m in lay.models}
    seen = set()
    for i, e in enumerate(entries):
        if not isinstance(e, dict) or not e.get("model"):
            out.append("surfaces[%d]: needs a model (a furniture model of %s)" % (i, lay.name))
            continue
        where = "surface %s%s" % (e["model"], ":" + str(e["surface"]) if e.get("surface") else "")
        out += ["%s: unknown key %r (keys: %s)" % (where, k, ", ".join(sorted(SURFACE_KEYS)))
                for k in sorted(set(e) - SURFACE_KEYS)]
        out += ["%s: %s" % (where, p) for p in _category_problems(e.get("categories"))]
        out += ["%s: %s must be a number >= 0, not %r" % (where, k, e[k]) for k in ("edge_margin", "gap", "weight")
                if k in e and not _number(e[k])]
        if "max_objects" in e and not (isinstance(e["max_objects"], int) and e["max_objects"] >= 0):
            out.append("%s: max_objects must be an int >= 0, not %r" % (where, e["max_objects"]))
        model = models.get(e["model"])
        if model is None:
            out.append("%s: the world %s has no model %r" % (where, lay.name, e["model"]))
            continue
        try:
            name = surfaces.surface_name(model["uri"], e.get("surface") or None)
            margin = e.get("edge_margin", block.get("edge_margin", EDGE_MARGIN))
            if _number(margin):
                surfaces.world_rect(model["pose"], surfaces.of(model["uri"])[name], float(margin))
        except (KeyError, ValueError) as exc:
            out.append("%s: %s" % (where, exc.args[0]))
            continue
        if (e["model"], name) in seen:
            out.append("%s: listed twice" % where)
        seen.add((e["model"], name))
    return out


def default_surfaces(lay, max_height=MAX_HEIGHT):
    """[(model name, surface name)] random objects use when a random: block lists no surfaces: every surface
    (config/model_surfaces.yaml) of every model of the world layout, except models marked objects: false and
    surfaces higher than max_height above the floor."""
    out = []
    for m in lay.models:
        found = surfaces.of(m["uri"])
        if not found or not surfaces.for_objects(m["uri"]):
            continue
        out += [(m["name"], name) for name, s in found.items()
                if surfaces.world_rect(m["pose"], s)["z"] <= max_height + 1e-9]
    return out


def make_area(model_name, uri, pose, surface=None, edge_margin=EDGE_MARGIN, gap=GAP, categories=None, weight=1.0,
              max_objects=None):
    """A surface of a furniture model (named model_name in the world, placed from uri at pose) objects can go on:
    {area_key, model, surface, rect (the surface in the world inside edge_margin), frame (its centre), edge_margin,
    gap, categories, weight, max_objects}. Raises KeyError / ValueError naming what is wrong."""
    name = surfaces.surface_name(uri, surface)
    s = surfaces.of(uri)[name]
    return {"area_key": "%s:%s" % (model_name, name), "model": model_name, "surface": name,
            "rect": surfaces.world_rect(pose, s, float(edge_margin)), "frame": surfaces.frame(pose, s),
            "edge_margin": float(edge_margin), "gap": float(gap), "categories": categories,
            "weight": float(weight), "max_objects": max_objects}


def random_areas(block, lay, pose_of=None):
    """The areas (make_area) of a random: block on the furniture of the layout lay: its surfaces, else
    default_surfaces. pose_of(model name) -> the furniture's world pose dict now, None for the layout's.
    Raises ValueError listing random_problems."""
    problems = random_problems(block, lay)
    if problems:
        raise ValueError("random: %s" % "; ".join(problems))
    models = {m["name"]: m for m in lay.models}
    explicit = block.get("surfaces") is not None
    entries = block["surfaces"] if explicit else [
        {"model": m, "surface": s} for m, s in default_surfaces(lay, float(block.get("max_height", MAX_HEIGHT)))]
    areas = []
    for e in entries:
        model = models[e["model"]]
        pose = (pose_of(model["name"]) if pose_of else None) or model["pose"]
        try:
            areas.append(make_area(model["name"], model["uri"], pose, e.get("surface") or None,
                                   e.get("edge_margin", block.get("edge_margin", EDGE_MARGIN)),
                                   e.get("gap", block.get("gap", GAP)),
                                   e.get("categories", block.get("categories")),
                                   e.get("weight", 1.0), e.get("max_objects")))
        except ValueError:  # the edge margin leaves nothing of a small surface
            if explicit:
                raise
    return areas


class NoRoom(RuntimeError):
    """An area has no free place left for an object."""


def sample_pose_with_rng(area, placed, rng, radius=0.0):
    """(x, y, z, yaw) in the world for an object of this radius on an area, clear of placed [(x, y, radius)]. The
    object stays inside the surface where it fits (its centre keeps radius from the edges; a 1 cm strip is always
    left)."""
    rect = dict(area["rect"])
    inset = max(0.0, radius - area.get("edge_margin", 0.0))  # what the radius needs beyond the edge margin
    rect["hx"], rect["hy"] = max(0.01, rect["hx"] - inset), max(0.01, rect["hy"] - inset)

    def draw():
        x, y = surfaces.sample(rect, rng)
        return x, y, rect["z"] + DROP, rng.uniform(-math.pi, math.pi)

    pose, tries = clearance.sample_clear(draw, lambda p: p[:2], radius, placed, MAX_TRIES, area.get("gap", GAP))
    if tries is None:
        raise NoRoom(f"Could not place another object on {area['area_key']}. Reduce the object count.")
    return pose


def eligible_uris(area, uris=None):
    """The catalogue objects an area takes: its categories, no taller than the surface's clearance, and with a
    bounding box that fits on the surface (a cushion does not go on a shelf board)."""
    clear = area["rect"].get("clearance")
    found = catalog.uris(area.get("categories"), None if clear is None else clear - 0.02)
    room = sorted(area["rect"].get("size") or [math.inf, math.inf])
    found = [u for u in found
             if all(side <= space for side, space in zip(sorted((catalog.entry(u).get("size") or [0, 0])[:2]), room))]
    return found if uris is None else [u for u in found if u in set(uris)]


def object_name(prefix, uri, n):
    """The entity name of the n-th object of a model in a draw: <prefix>_<model>_<n> (the model as _model_word). The name says the model, so an
    entity never changes its model between draws (Isaac Sim and MuJoCo keep an entity under its name)."""
    return "%s_%s_%d" % (prefix, _model_word(uri), n)


def _model_word(uri):
    """The model of a uri as a word every simulator takes in a name (ycb_065-a_cups -> ycb_065_a_cups: a USD prim
    name has letters, digits and _ only)."""
    return re.sub(r"[^A-Za-z0-9_]", "_", catalog.name_of(uri))


def entity_uris(names, prefix=DEFAULT_PREFIX):
    """{uri: [entity names]} of the catalogue objects among entity names made by object_name."""
    by_model = {_model_word(u): u for u in catalog.uris()}
    out = {}
    for name in sorted(names):
        model, _, n = name[len(prefix) + 1:].rpartition("_")
        if name.startswith(prefix + "_") and n.isdigit() and model in by_model:
            out.setdefault(by_model[model], []).append(name)
    return out


def place(count, areas, rng, uris=None, prefix=DEFAULT_PREFIX, placed=None, names=None):
    """count objects on the areas: [{name, uri, pose (x, y, z, yaw) in the world, area}]. uris narrows the
    catalogue; placed {area_key: [(x, y, radius)]} are what already stands there. names {uri: [entity names]}
    (entity_uris) limits the draw to entities that exist: each is placed at most once, and count is capped at their
    number (a simulator that cannot add objects to a running scene)."""
    if count < 0:
        raise ValueError("the object count must be >= 0")
    free = None if names is None else {u: list(n) for u, n in names.items() if n}
    if free is not None:
        uris = [u for u in free if uris is None or u in set(uris)]
        count = min(count, sum(len(n) for n in free.values()))
    used = {}
    placements = {a["area_key"]: list((placed or {}).get(a["area_key"], [])) for a in areas}
    taken = {a["area_key"]: 0 for a in areas}
    choices = {a["area_key"]: eligible_uris(a, uris) for a in areas}
    specs = []
    for index in range(1, count + 1):
        open_areas = [a for a in areas if choices[a["area_key"]]
                      and (a.get("max_objects") is None or taken[a["area_key"]] < int(a["max_objects"]))]
        while True:  # an area that is full for the object drawn is left out, and another one is drawn
            if not open_areas:
                raise RuntimeError("No surface has room for object %d of %d. Reduce the count, or raise "
                                   "max_objects." % (index, count))
            area = rng.choices(open_areas, weights=[a.get("weight", 1.0) for a in open_areas], k=1)[0]
            options = [u for u in choices[area["area_key"]] if free is None or free.get(u)]
            if not options:  # every entity this area takes is placed already
                open_areas = [a for a in open_areas if a is not area]
                continue
            uri = rng.choice(options)
            radius = float(catalog.entry(uri).get("radius", 0.0))
            try:
                x, y, z, yaw = sample_pose_with_rng(area, placements[area["area_key"]], rng, radius)
                break
            except NoRoom:
                open_areas = [a for a in open_areas if a is not area]
        z -= float(catalog.entry(uri).get("bottom", 0.0))
        placements[area["area_key"]].append((x, y, radius))
        taken[area["area_key"]] += 1
        used[uri] = used.get(uri, 0) + 1
        name = free[uri].pop(0) if free is not None else object_name(prefix, uri, used[uri])
        specs.append({"name": name, "uri": uri, "pose": (x, y, z, yaw), "area": area})
    return specs


def on_surface_entry(spec):
    """A placed object (place(), its area) as a task model entry: {name, uri, on_surface: {model, surface}, pose
    {x, y, z, yaw} measured from the surface centre}."""
    x, y, z, yaw = spec["pose"]
    local = to_frame(spec["area"]["frame"], {"x": x, "y": y, "z": z, "yaw": yaw})
    return {"name": spec["name"], "uri": spec["uri"],
            "on_surface": {"model": spec["area"]["model"], "surface": spec["area"]["surface"]},
            "pose": {k: local[k] for k in ("x", "y", "z", "yaw")}}


def draw_count(count, rng):
    """The object count of a random: block: an int, or [lo, hi] drawn."""
    if isinstance(count, (list, tuple)):
        return rng.randint(int(count[0]), int(count[1]))
    return int(count)


def expand(block, lay, rng=None, obstacles=(), pose_of=None, names=None):
    """The objects of a random: block on the world layout lay, drawn now: task model entries [{name, uri,
    on_surface: {model, surface}, pose: {x, y, z, yaw}}] (on_surface_entry). rng: default random.Random(seed of the
    block), so a block with a seed gives the same objects every time. obstacles [(x, y, z, radius)] in the world (the
    fixed models of the task) block the surfaces they stand near; pose_of(model name) -> the furniture's world
    pose dict now (None: the layout's). names: see place()."""
    rng = rng or random.Random(block.get("seed") if isinstance(block, dict) else None)
    areas = random_areas(block, lay, pose_of)
    count = draw_count(block.get("count", DEFAULT_COUNT), rng)
    placed = {a["area_key"]: [(x, y, r) for x, y, z, r in obstacles
                              if -NEAR_BELOW <= z - a["rect"]["z"] <= NEAR_ABOVE] for a in areas}
    specs = place(count, areas, rng, prefix=block.get("prefix", DEFAULT_PREFIX), placed=placed, names=names)
    return [on_surface_entry(s) for s in specs]


_PLAIN_KEY = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
_YAML_WORDS = {"yes", "no", "on", "off", "true", "false", "null"}


def _flow(value):
    """A value as YAML flow text: strings double-quoted, numbers to 0.1 mm / 1e-4 rad."""
    if isinstance(value, dict):
        return "{%s}" % ", ".join("%s: %s" % (_key(k), _flow(v)) for k, v in value.items())
    if isinstance(value, (list, tuple)):
        return "[%s]" % ", ".join(_flow(v) for v in value)
    if isinstance(value, bool):
        return "true" if value else "false"
    if value is None:
        return "null"
    if isinstance(value, float):
        text = ("%.4f" % value).rstrip("0").rstrip(".")
        return "0.0" if text in ("", "-0") else text if "." in text else text + ".0"
    if isinstance(value, int):
        return str(value)
    return json.dumps(str(value))


def _key(key):
    key = str(key)
    return key if _PLAIN_KEY.fullmatch(key) and key.lower() not in _YAML_WORDS else json.dumps(key)


def task_text(world, models, note=""):
    """YAML text of a task (ADR 0003) for the world, with the models in order. A model is a task
    model entry {name, uri, pose, on_surface?, static?, ...}: an object on a surface (expand), a person as a static
    model at a world pose, or any other model a task file holds."""
    lines = ["# Task (ADR 0003): %d model%s in %s.%s" % (len(models), "" if len(models) == 1 else "s", world,
                                                         " " + note if note else ""),
             "# Launch the world with it: ros2 launch sobits_sim_worlds world.launch.py world:=%s task:=<this task>"
             % world,
             "world: %s" % json.dumps(str(world))]
    if not models:
        lines.append("models: {}")
    else:
        lines.append("models:")
    for m in models:
        spec = {k: v for k, v in m.items() if k != "name"}
        lines.append("  %s: %s" % (_key(m["name"]), _flow(spec)))
    return "\n".join(lines) + "\n"


def problems(task_dirs=()):
    """What is wrong with the surfaces and the tasks' use of them: [(level, text)]. Every static model a layout
    places is listed in config/model_surfaces.yaml (with surfaces, or with none); every task of config/tasks (and of
    task_dirs, other packages' config/tasks) loads, and one whose world is a layout has a valid random: block and
    on_surface models that name a model of its world and a surface that model has."""
    from sobits_sim_worlds.scene import spec
    from sobits_sim_worlds.worldgen import layout

    out, unlisted = [], set()
    for name in layout.names():
        for m in layout.load(name).static:
            if surfaces.model_key(m["uri"]) and surfaces.of(m["uri"]) is None:
                unlisted.add(surfaces.model_key(m["uri"]))
    out += [("error", "model_surfaces: %s is not listed (scripts/measure_models.py surfaces %s --write; "
                      "surfaces: {} if it has none)" % (m, m)) for m in sorted(unlisted)]
    for folder in (spec.TASKS_DIR,) + tuple(Path(d) for d in task_dirs):
        for path in sorted(Path(folder).glob("*.yaml")):
            name = path.stem if Path(folder) == spec.TASKS_DIR else str(path)
            try:
                scene = spec.load(path)
            except (ValueError, OSError) as exc:
                out.append(("error", "task %s: %s" % (name, exc)))
                continue
            out += [("error", "task %s: %s" % (name, text)) for text in task_problems(scene)]
    return out


def task_problems(scene):
    """What is wrong with the random: block and the on_surface models of a task (texts); nothing for a task whose
    world is not a layout."""
    from sobits_sim_worlds.worldgen import layout

    if not scene.world or not layout.exists(scene.world):
        return []
    lay = layout.load(scene.world)
    models = {m["name"]: m for m in lay.models}
    out = []
    if scene.random is not None:
        out += ["random: %s" % p for p in random_problems(scene.random, lay)]
    for e in scene.models + scene.pool:
        on = e.get("on")
        if not on:
            continue
        if on["model"] not in models:
            out.append("%s: on_surface: the world %s has no model %r" % (e["name"], lay.name, on["model"]))
            continue
        try:
            surfaces.surface_name(models[on["model"]]["uri"], on.get("surface") or None)
        except KeyError as exc:
            out.append("%s: on_surface: %s" % (e["name"], exc.args[0]))
    return out


def main(argv=None):
    """scripts/generate_random_task.py: write a task with random objects on the furniture of a world."""
    from sobits_sim_worlds.scene import spec

    ap = argparse.ArgumentParser(description="Write a task: random objects (config/object_catalog.yaml) on the "
                                 "furniture of a world, each standing on a surface (on_surface). Launch it with "
                                 "world.launch.py world:=<world> task:=<the task>.")
    ap.add_argument("--world", "--base-world", dest="world", default="",
                    help="world layout (a name of config/worlds, or a file); default: the world of --task")
    ap.add_argument("--task", default="", help="task with a random: block (default: "
                    "<world>_random when it exists, else every default surface of the world)")
    ap.add_argument("--output", required=True, help="task file to write (e.g. config/tasks/<name>.yaml)")
    ap.add_argument("--seed", type=int, default=None, help="seed for the same objects again (default: the task's)")
    ap.add_argument("--object-count", type=int, default=None, help="number of objects (default: the task's count)")
    ap.add_argument("--object-prefix", default=None, help="prefix of the object names (default: the task's, random)")
    args = ap.parse_args(argv)
    if not (args.world or args.task):
        ap.error("give --world or --task")

    scene = spec.random_task(args.task, args.world)
    models = scene.random_models(count=args.object_count, seed=args.seed, prefix=args.object_prefix)
    seed = args.seed if args.seed is not None else (scene.random or {}).get("seed")
    note = "Generated by generate_random_task.py from %s%s." % (
        ("task %s" % scene.name) if scene.path.is_file() else "the default surfaces",
        "" if seed is None else ", seed %d" % seed)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(task_text(scene.world_name(), scene.raw_models() + models, note))
    print("wrote %s (%d models)" % (output, len(models)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
