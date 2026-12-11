"""How each simulator answers simulation_interfaces (ADR 0002): one SimProfile per simulator, no ROS imports.

  gz      ros_gz_sim gzserver (world.launch.py) under /gzserver; entities are model names; model://<m> is spawned
          as is; a taken name fails with RESULT_OPERATION_FAILED; remove deletes; moves go through Gazebo's own
          /world/<world>/set_pose (sim_control.gz_native: gzserver's set_entity_state leaves a velocity command).
  isaac   isaacsim.ros2.sim_control at the root; entities are prim paths "/<name>", moved through the model's rigid
          child prim; model://<m> becomes <asset_root>/usd/models/<m>/<m>.usda; remove parks (deleting a physics prim
          while playing breaks ros2_control and sensor views); robots move through /isaac_sim/set_robot_state.
          on-demand uris (simready://, toxsam://, primitive://, real2sim://; importers) are built on first use:
          Isaac and gz spawn the cached USD / model.sdf, MuJoCo the cached MJCF.
  mujoco  mujoco_ros2_control's mujoco_sim_server under /mujoco_sim_server (sim_world.launch.py); entities are
          spawned names and the world's free bodies; model:// and the on-demand uris become an MJCF made spawnable
          (mujoco.world.spawnable: free joint, own pose removed) under <asset root>/mujoco_spawn; remove deletes
          (the world's own objects too, until a reset_simulation with SCOPE_SPAWNED).
"""
import os
import re
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Optional

from sobits_sim_worlds.assets import layout
from sobits_sim_worlds import importers
from sobits_sim_worlds.importers import simready

# Park slots: off the arena on the floor plane, one per entity.
PARK_X, PARK_Y, PARK_Z, PARK_STEP = 20.0, 20.0, 0.05, 1.0
# gz-usd puts PhysicsRigidBodyAPI on the link prim, one level under the model.
_RIGID_RE = re.compile(r'(?:def Xform|over) "([^"]+)"\s*\(\s*(?:prepend )?apiSchemas = \[[^\]]*"PhysicsRigidBodyAPI"')


def default_asset_root():
    """$SOBITS_SIM_ASSET_ROOT, else this package's export/ (the source tree, as symlink-install keeps it)."""
    root = os.environ.get('SOBITS_SIM_ASSET_ROOT', '')
    return Path(os.path.expanduser(root)).resolve() if root else layout.EXPORT_DIR


def model_name(uri):
    """'model://trash_box' and 'model://trash_box/' -> 'trash_box'; None for any other uri."""
    return uri[len('model://'):].strip('/') or None if uri.startswith('model://') else None


on_demand = importers.on_demand  # the importer that builds a scheme uri on first use, else None


def is_relative_path(uri):
    """'_staging_cup_plate/cup.usda' -> True; model://, file://, /abs and '' -> False."""
    return bool(uri) and '://' not in uri and not os.path.isabs(os.path.expanduser(uri))


def rigid_body_child(usd_path):
    """Name of the first rigid-body prim in an ASCII USD file; None if static or unreadable."""
    try:
        match = _RIGID_RE.search(Path(usd_path).read_text())
    except OSError:
        return None
    return match.group(1) if match else None


def park_pose(slot):
    """(x, y, z) of park slot n."""
    return PARK_X + slot * PARK_STEP, PARK_Y, PARK_Z


@dataclass(frozen=True)
class SimProfile:
    name: str
    prefix: str                   # service namespace
    path_names: bool              # entities are "/<name>" (Isaac prim paths)
    park_on_remove: bool          # remove teleports to a park slot instead of DeleteEntity
    taken_by_failure: bool        # a taken name answers RESULT_OPERATION_FAILED (check get_entities)
    robot_state_service: Optional[str] = None   # robots teleport through this SetEntityState service
    native_set_pose: bool = False   # gz: moves through /world/<world>/set_pose (gz_native), not set_entity_state
    ground_truth: Optional[str] = None  # robot pose topic under its namespace (Odometry); None: get_entity_state
    pause_teleport: bool = False  # pause around robot teleports (Isaac: the only one that keeps the articulation)

    def service(self, name):
        return '%s/%s' % (self.prefix.rstrip('/'), name.lstrip('/'))

    def entity(self, name, body=None):
        """Entity id of a scene name; body: the rigid child prim to move (Isaac)."""
        if not self.path_names:
            return name
        return '/%s/%s' % (name, body) if body else '/' + name

    def resolve_uri(self, uri, asset_root=None, static=False):
        """The uri this simulator spawns from. A relative path (no scheme) is a file under the asset root, so scene
        files carry no machine paths; Isaac turns model://<m> into <asset root>/usd/models/<m>/<m>.usda. A spawned model
        is free unless static; MuJoCo and Isaac spawn a copy where the export says otherwise (<asset root>/mujoco_spawn,
        usd_spawn)."""
        root = Path(asset_root) if asset_root else default_asset_root()
        importer = on_demand(uri)
        if importer is not None:
            path = str(importer.ensure(uri, self.name, root))
            if self.name == 'isaac':
                return self._isaac_spawnable(path, uri, root, static)
            return self._spawnable(path, uri, root, static) if self.name == 'mujoco' else path
        if self.name == 'mujoco' and not is_relative_path(uri):
            from sobits_sim_worlds.worldgen.compose import model_name as exported_model
            model = exported_model(uri)  # model:// and Fuel uris: the exported MJCF, as the world composer uses
            return self._spawnable(str(root / layout.model_file('mjcf', model)), uri, root, static) if model else uri
        from sobits_sim_worlds.assets import fuel
        if fuel.is_fuel(uri):  # model://fuel_<name> or fuel://: Gazebo spawns Fuel models by URL
            uri = fuel.url(uri)
        if is_relative_path(uri):
            return str(root / uri)
        model = model_name(uri)
        if self.name != 'isaac' or model is None:
            return uri
        return self._isaac_spawnable(str(root / layout.model_file('usd', model)), uri, root, static)

    @staticmethod
    def _spawnable(path, uri, root, static=False):
        from sobits_sim_worlds.mujoco import world
        return world.spawnable(path, uri, str(root / layout.SPAWN), static)

    @staticmethod
    def _isaac_spawnable(path, uri, root, static):
        from sobits_sim_worlds.worldgen import usd_world
        return usd_world.spawnable(path, uri, static, str(root / layout.SPAWN_USD))

    def moved_body(self, uri, asset_root=None):
        """Rigid child prim moved instead of the model root (Isaac), else None."""
        if self.name != 'isaac' or not uri:
            return None
        path = self.resolve_uri(uri, asset_root)
        return simready.rigid_body(path) if simready.is_simready(uri) else rigid_body_child(path)


PROFILES = {
    'gz': SimProfile('gz', '/gzserver', path_names=False, park_on_remove=False, taken_by_failure=True,
                     native_set_pose=True),
    'isaac': SimProfile('isaac', '', path_names=True, park_on_remove=True, taken_by_failure=False,
                        robot_state_service='/isaac_sim/set_robot_state', ground_truth='isaac/ground_truth',
                        pause_teleport=True),
    'mujoco': SimProfile('mujoco', '/mujoco_sim_server', path_names=False, park_on_remove=False,
                         taken_by_failure=False, ground_truth='mujoco/ground_truth'),
}


AUTO = 'auto'


def detect(service_names):
    """The simulator answering get_entity_state among service_names ('gz', 'isaac' or 'mujoco'), None if none or
    more than one does (then name it)."""
    names = set(service_names)
    found = [n for n, p in PROFILES.items() if p.service('get_entity_state') in names]
    return found[0] if len(found) == 1 else None


def profile(sim, prefix=None):
    """The profile of sim ('gz', 'isaac', 'mujoco'); prefix overrides its service namespace."""
    try:
        p = PROFILES[sim]
    except KeyError:
        raise ValueError('unknown simulator %r (one of %s)' % (sim, ', '.join(PROFILES))) from None
    if prefix is None:
        return p
    return replace(p, prefix=prefix)
