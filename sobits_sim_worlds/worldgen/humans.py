import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

from sobits_sim_worlds.worldgen.placement import rect_half_extents
from sobits_sim_worlds.assets.sdf_models import model_roots, parse_pose, resolve_uri, world_includes


HUMAN_RADIUS = 0.35
HUMAN_WALL_CLEARANCE = 0.25
HUMAN_HUMAN_CLEARANCE = 0.85
FLOOR_OBJECT_Z_THRESHOLD = 0.05
CEILING_Z = 1.8            # collisions wholly above this do not block a person (m)
OPEN_WORLD_MARGIN = 1.0     # floor around the furniture of a world without walls (m)
FLOOR_INCLUDE_NAMES = {'floor_plane', 'ground_plane'}
FRAME_NAME_SUFFIX = '_frame'
FLOOR_MODEL_URI = 'model://wrc_ground_plane'
FRAME_MODEL_URIS = {'model://rcjo2025_frame'}

MODEL_FOOTPRINT_OVERRIDES = {
    'aws_robomaker_residential_SofaB_01': [(0.0, 0.0, 0.95, 0.95, 0.0)],
    'aws_robomaker_residential_Bed_01': [(0.0, 0.0, 2.06, 2.02, 0.0)],
    'kachaka_shelf': [(0.0, 0.22, 0.46, 0.44, 0.0)],
}


def _is_floor(include):
    return (include.get('name') in FLOOR_INCLUDE_NAMES or (include.get('name') or '').startswith('floor_plane')
            or include.get('uri') == FLOOR_MODEL_URI)


def _is_frame(include):
    return (include.get('name') or '').endswith(FRAME_NAME_SUFFIX) or include.get('uri') in FRAME_MODEL_URIS


def inline_model_rects(world_path, nested=True):
    """(min_x, max_x, min_y, max_y) of the box collisions of the models written in the world file itself (the walls
    and doors of a shell), nested models (doors) included unless nested is False; what is wholly above a person (a ceiling) is left out."""
    world = ET.parse(world_path).getroot().find('world')
    rects = []

    def walk(el, x, y, z, yaw, depth=0):
        for child in el:
            if child.tag not in ('model', 'link', 'collision'):
                continue
            px, py, pz, _r, _p, pyaw = parse_pose(child.findtext('pose', default=''))
            cx = x + px * math.cos(yaw) - py * math.sin(yaw)
            cy = y + px * math.sin(yaw) + py * math.cos(yaw)
            if child.tag != 'collision':
                if child.tag != 'model' or depth == 0 or nested:
                    walk(child, cx, cy, z + pz, yaw + pyaw, depth + (child.tag == 'model'))
                continue
            size = child.findtext('geometry/box/size')
            if size is None:
                continue
            sx, sy, sz = (float(v) for v in size.split())
            if z + pz - sz / 2.0 > CEILING_Z:
                continue
            hx, hy = rect_half_extents(sx, sy, yaw + pyaw)
            rects.append((cx - hx, cx + hx, cy - hy, cy + hy))

    for model in world.findall('model') if world is not None else []:
        walk([model], 0.0, 0.0, 0.0, 0.0)
    return rects


def transform_rect(center_x, center_y, size_x, size_y, local_yaw, world_pose):
    world_x, world_y, _z, _roll, _pitch, world_yaw = world_pose
    cos_yaw = math.cos(world_yaw)
    sin_yaw = math.sin(world_yaw)

    rotated_center_x = world_x + center_x * cos_yaw - center_y * sin_yaw
    rotated_center_y = world_y + center_x * sin_yaw + center_y * cos_yaw
    half_x, half_y = rect_half_extents(size_x, size_y, local_yaw + world_yaw)

    return (
        rotated_center_x - half_x,
        rotated_center_x + half_x,
        rotated_center_y - half_y,
        rotated_center_y + half_y,
    )


def model_collision_rects(models_root, model_uri):
    if model_uri.startswith('model://'):
        override = MODEL_FOOTPRINT_OVERRIDES.get(model_uri.removeprefix('model://'))
        if override is not None:
            return override
    try:
        model_sdf_path = resolve_uri(model_uri, roots=[Path(models_root), *model_roots()])
    except RuntimeError:
        return []

    model_root = ET.fromstring(Path(model_sdf_path).read_text(encoding='utf-8'))
    rects = []
    for collision in model_root.findall('.//collision'):
        pose = parse_pose(collision.findtext('pose', default='0 0 0 0 0 0'))
        geometry = collision.find('geometry')
        if geometry is None:
            continue

        box = geometry.find('box')
        if box is not None:
            size = [float(value) for value in box.findtext('size').split()]
            rects.append((pose[0], pose[1], size[0], size[1], pose[5]))
            continue

        cylinder = geometry.find('cylinder')
        if cylinder is not None:
            radius = float(cylinder.findtext('radius'))
            rects.append((pose[0], pose[1], 2.0 * radius, 2.0 * radius, 0.0))

    return rects


def build_obstacles_and_bounds(world_file_path, models_root):
    """(floor bounds (min_x, max_x, min_y, max_y) a person may stand in, obstacle rectangles) of a world file.
    The bounds are the inside of the walls: the models written in the world (a shell's frame), or an included frame
    model; a world without walls gives the area of its furniture plus a margin."""
    includes = world_includes(world_file_path)
    walls = inline_model_rects(world_file_path, nested=False)  # a door swung open is not the edge of the floor
    obstacles = inline_model_rects(world_file_path)
    furniture = []

    for include in includes:
        if not include['name'] or not include['uri'] or _is_floor(include):
            continue
        if include['pose'][2] > FLOOR_OBJECT_Z_THRESHOLD:
            continue
        rects = [transform_rect(*rect, include['pose'])
                 for rect in model_collision_rects(models_root, include['uri'])]
        (walls if _is_frame(include) else furniture).extend(rects)
        obstacles.extend(rects)

    inset = HUMAN_RADIUS + HUMAN_WALL_CLEARANCE if walls else -OPEN_WORLD_MARGIN
    around = walls or furniture
    if not around:
        raise RuntimeError('Could not infer floor bounds: %s has no walls and no furniture.' % world_file_path)
    floor_bounds = (min(r[0] for r in around) + inset, max(r[1] for r in around) - inset,
                    min(r[2] for r in around) + inset, max(r[3] for r in around) - inset)
    return floor_bounds, obstacles


def point_collides(x, y, obstacles, radius):
    for min_x, max_x, min_y, max_y in obstacles:
        if (min_x - radius) <= x <= (max_x + radius) and (min_y - radius) <= y <= (max_y + radius):
            return True
    return False


def generate_human_spawn_poses(world_file_path, models_root, human_count, seed_text, reserved_poses=None):
    if human_count <= 0:
        return []

    floor_bounds, obstacles = build_obstacles_and_bounds(world_file_path, models_root)
    rng = random.Random()
    if seed_text:
        rng.seed(f'human::{seed_text}')

    all_poses = list(reserved_poses) if reserved_poses else []
    poses = []
    for _ in range(human_count):
        pose = None
        for _trial in range(2000):
            x = rng.uniform(floor_bounds[0], floor_bounds[1])
            y = rng.uniform(floor_bounds[2], floor_bounds[3])
            yaw = rng.uniform(-math.pi, math.pi)

            if point_collides(x, y, obstacles, HUMAN_RADIUS):
                continue
            if any(math.dist((x, y), (px, py)) < HUMAN_HUMAN_CLEARANCE for px, py, _pz, _pyaw in all_poses):
                continue

            pose = (x, y, 0.0, yaw)
            break

        if pose is None:
            raise RuntimeError('Could not find enough free floor positions for the requested humans.')
        poses.append(pose)
        all_poses.append(pose)

    return poses


def generate_human_spawn_poses_near_room(world_file_path, models_root, room_name, human_count, seed_text):
    if human_count <= 0:
        return []

    includes = world_includes(world_file_path)
    room_centers = []
    for include in includes:
        name = include.get('name') or ''
        if name.startswith(f'{room_name}#') and include['pose'][2] <= FLOOR_OBJECT_Z_THRESHOLD:
            room_centers.append((include['pose'][0], include['pose'][1]))

    if not room_centers:
        raise RuntimeError(f'Could not find floor-level furniture in room {room_name!r}.')

    center_x = sum(x for x, _ in room_centers) / len(room_centers)
    center_y = sum(y for _, y in room_centers) / len(room_centers)

    floor_bounds, obstacles = build_obstacles_and_bounds(world_file_path, models_root)
    rng = random.Random()
    if seed_text:
        rng.seed(f'human-room::{room_name}::{seed_text}')

    poses = []
    for _ in range(human_count):
        pose = None
        for _trial in range(2000):
            radius = rng.uniform(0.3, 1.8)
            angle = rng.uniform(-math.pi, math.pi)
            x = center_x + radius * math.cos(angle)
            y = center_y + radius * math.sin(angle)
            yaw = rng.uniform(-math.pi, math.pi)

            if not (floor_bounds[0] <= x <= floor_bounds[1] and floor_bounds[2] <= y <= floor_bounds[3]):
                continue
            if point_collides(x, y, obstacles, HUMAN_RADIUS):
                continue
            if any(math.dist((x, y), (px, py)) < HUMAN_HUMAN_CLEARANCE for px, py, _pz, _pyaw in poses):
                continue

            pose = (x, y, 0.0, yaw)
            break

        if pose is None:
            raise RuntimeError(f'Could not find enough free floor positions near room {room_name!r}.')
        poses.append(pose)

    return poses
