"""Random objects on the furniture of a world (random_world.launch.py, random_world_manager.py, GPSR worlds).

What can be placed is config/object_catalog.yaml (category, radius, height); where is the world layout's
placement_areas, each a surface (config/model_surfaces.yaml) of one of the world's models. Objects keep clear of
each other by their radius (randomization.clearance, the rule of the world reset too). The result is a list of specs,
or a world layout that extends the base world (layout_text)."""

import argparse
import math
import random
from pathlib import Path

import yaml

from sobits_sim_worlds.assets.sdf_models import world_includes
from sobits_sim_worlds.randomization import clearance
from sobits_sim_worlds.worldgen import catalog, surfaces

DEFAULT_OBJECT_PREFIX = "random_ycb"
DROP = 0.005      # objects start this far above the surface and settle on it (m)
GAP = 0.01        # free space kept between two objects, on top of their radii (m)
MAX_TRIES = 200   # draws for one object before giving up
AREA_KEYS = {"name", "surface_name", "edge_margin", "gap", "allowed_categories", "selection_weight", "max_objects"}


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


def placement_area_specs(config):
    """The placement_areas of a world layout (a name or a file), or of any YAML file with a placement_areas key."""
    lay = _layout_of(config)
    if lay is not None:
        return lay.placement_areas
    path = Path(str(config))
    if path.is_file():
        return (yaml.safe_load(path.read_text()) or {}).get("placement_areas")
    raise FileNotFoundError(f"placement config {config!r} is neither a file nor a world layout")


def area_problems(area):
    """What is wrong with one placement area of a layout (texts)."""
    out = ["unknown key %r (keys: %s)" % (k, ", ".join(sorted(AREA_KEYS))) for k in sorted(set(area) - AREA_KEYS)]
    known = set(catalog.categories())
    out += ["unknown category %r (object_catalog has: %s)" % (c, ", ".join(sorted(known)))
            for c in area.get("allowed_categories") or [] if c not in known]
    return out


def load_placement_areas(config, base_world):
    """The placement areas of config (a world layout, or a YAML file with placement_areas) on the furniture of
    base_world, each with its surface as a rectangle in the world (surfaces.world_rect)."""
    specs = placement_area_specs(config)
    if not specs:
        raise RuntimeError(f"No placement_areas were found in: {config}")
    models = world_models(base_world)

    areas = []
    for area in specs:
        name, surface_name = area["name"], area.get("surface_name")
        where = "placement area %s%s" % (name, ":" + surface_name if surface_name else "")
        problems = area_problems(area)
        if problems:
            raise RuntimeError("%s: %s" % (where, "; ".join(problems)))
        if name not in models:
            raise RuntimeError(f"{where}: the world {base_world} has no model {name!r}")
        try:
            surface = surfaces.surface(models[name]["uri"], surface_name)
            rect = surfaces.world_rect(models[name]["pose"], surface, float(area.get("edge_margin", 0.0)))
        except (KeyError, ValueError) as exc:
            raise RuntimeError("%s: %s" % (where, exc.args[0])) from exc
        areas.append({
            "area_key": "%s:%s" % (name, surface_name or surfaces.DEFAULT),
            "name": name,
            "rect": rect,
            "edge_margin": float(area.get("edge_margin", 0.0)),
            "gap": float(area.get("gap", GAP)),
            "allowed_categories": area.get("allowed_categories"),
            "selection_weight": float(area.get("selection_weight", 1.0)),
            "max_objects": area.get("max_objects"),
        })
    return areas


class NoRoom(RuntimeError):
    """An area has no free place left for an object."""


def problems():
    """What is wrong with the surfaces and placement areas of the world layouts: [(level, text)]. Every static model
    a layout places is listed in config/model_surfaces.yaml (with surfaces, or with none), and every placement area
    names a model of its world and a surface that model has."""
    from sobits_sim_worlds.worldgen import layout

    out, unlisted = [], set()
    for name in layout.names():
        lay = layout.load(name)
        for m in lay.static:
            if surfaces.model_key(m["uri"]) and surfaces.of(m["uri"]) is None:
                unlisted.add(surfaces.model_key(m["uri"]))
        if lay.placement_areas:
            try:
                load_placement_areas(name, name)
            except RuntimeError as exc:
                out.append(("error", "world layout %s: %s" % (name, exc)))
    out += [("error", "model_surfaces: %s is not listed (scripts/measure_models.py surfaces %s --write; "
                      "surfaces: {} if it has none)" % (m, m)) for m in sorted(unlisted)]
    return out


def sample_pose_with_rng(area, placed, rng, radius=0.0):
    """(x, y, z, yaw) for an object of this radius on an area, clear of placed [(x, y, radius)]. The object stays
    inside the surface where it fits (its centre keeps radius from the edges; a 1 cm strip is always left)."""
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
    """The catalogue objects an area takes: its allowed_categories, no taller than the surface's clearance, and
    with a bounding box that fits on the surface (a cushion does not go on a shelf board)."""
    clear = area["rect"].get("clearance")
    found = catalog.uris(area.get("allowed_categories"), None if clear is None else clear - 0.02)
    room = sorted(area["rect"].get("size") or [math.inf, math.inf])
    found = [u for u in found
             if all(side <= space for side, space in zip(sorted((catalog.entry(u).get("size") or [0, 0])[:2]), room))]
    return found if uris is None else [u for u in found if u in set(uris)]


def generate_random_object_specs_from_data(object_count, placement_areas, uris=None,
                                           object_prefix=DEFAULT_OBJECT_PREFIX, rng=None, placed=None):
    """object_count objects on the areas: [{name, uri, pose (x, y, z, yaw), static: False, area_key,
    placement_name}]. uris narrows the catalogue; placed {area_key: [(x, y, radius)]} are objects already there."""
    if object_count < 0:
        raise ValueError("object_count must be >= 0")
    rng = rng or random
    placements = {area["area_key"]: list((placed or {}).get(area["area_key"], [])) for area in placement_areas}
    choices = {area["area_key"]: eligible_uris(area, uris) for area in placement_areas}
    specs = []

    for index in range(1, object_count + 1):
        open_areas = [a for a in placement_areas if choices[a["area_key"]]
                      and (a.get("max_objects") is None or len(placements[a["area_key"]]) < int(a["max_objects"]))]
        while True:  # an area that is full for the object drawn is left out, and another one is drawn
            if not open_areas:
                raise RuntimeError("No placement area has room for object %d of %d. Reduce the object count, or "
                                   "raise max_objects." % (index, object_count))
            area = rng.choices(open_areas, weights=[a.get("selection_weight", 1.0) for a in open_areas], k=1)[0]
            uri = rng.choice(choices[area["area_key"]])
            radius = float(catalog.entry(uri).get("radius", 0.0))
            try:
                x, y, z, yaw = sample_pose_with_rng(area, placements[area["area_key"]], rng, radius)
                break
            except NoRoom:
                open_areas = [a for a in open_areas if a is not area]
        z -= float(catalog.entry(uri).get("bottom", 0.0))
        placements[area["area_key"]].append((x, y, radius))
        specs.append({
            "name": f"{object_prefix}_{index:02d}",
            "uri": uri,
            "pose": (x, y, z, yaw),
            "static": False,
            "area_key": area["area_key"],
            "placement_name": area["name"],
        })
    return specs


def generate_random_object_specs(base_world, placement_config, object_count,
                                 object_prefix=DEFAULT_OBJECT_PREFIX, seed=None):
    """Random objects for a world: base_world places the furniture (a layout, or a world SDF file),
    placement_config names the areas (a layout, or a YAML file); the same seed gives the same objects."""
    rng = random.Random(seed) if seed is not None else random.Random()
    areas = load_placement_areas(placement_config, base_world)
    return generate_random_object_specs_from_data(object_count, areas, object_prefix=object_prefix, rng=rng)


def layout_text(base, specs, note=""):
    """YAML text of a world layout: the layout `base` plus the objects of specs (free bodies)."""
    head = "# World layout (ADR 0006): %s plus %d placed object%s.%s\n" % (
        base, len(specs), "" if len(specs) == 1 else "s", " " + note if note else "")
    lines = [head + "extends: %s" % base]
    for kind, static in (("static", True), ("dynamic", False)):
        models = [s for s in specs if bool(s.get("static", False)) == static]
        if models:
            lines.append("%s:" % kind)
        for s in models:
            x, y, z, yaw = s["pose"]
            lines.append('  %s: {uri: "%s", pose: {x: %.4f, y: %.4f, z: %.4f, yaw: %.4f}}'
                         % (s["name"], s["uri"], x, y, z, yaw))
    return "\n".join(lines) + "\n"


def extract_random_object_specs_from_world(world_path, object_prefix=DEFAULT_OBJECT_PREFIX):
    prefix = f"{object_prefix}_"
    specs = [
        {
            "name": inc["name"],
            "uri": inc["uri"],
            "pose": (inc["pose"][0], inc["pose"][1], inc["pose"][2], inc["pose"][5]),
            "static": inc["static"] is True,
        }
        for inc in world_includes(world_path)
        if inc["name"] and inc["name"].startswith(prefix)
    ]
    specs.sort(key=lambda spec: spec["name"])
    return specs


def main():
    parser = argparse.ArgumentParser(description="Write a world layout: a base world plus random objects.")
    parser.add_argument("--base-world", required=True, help="World layout to extend (a name of config/worlds).")
    parser.add_argument("--placement-config", default="", help="Layout or YAML with placement_areas "
                        "(default: the base world's).")
    parser.add_argument("--output", required=True, help="Layout file to write (<name>.yaml).")
    parser.add_argument("--seed", type=int, default=None, help="Seed for the same objects again.")
    parser.add_argument("--object-count", type=int, default=6, help="Number of objects to place.")
    parser.add_argument("--object-prefix", default=DEFAULT_OBJECT_PREFIX, help="Prefix of the object names.")
    args = parser.parse_args()

    specs = generate_random_object_specs(args.base_world, args.placement_config or args.base_world,
                                         args.object_count, object_prefix=args.object_prefix, seed=args.seed)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(layout_text(args.base_world, specs, "" if args.seed is None else "seed %d" % args.seed))


if __name__ == "__main__":
    main()
