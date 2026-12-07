"""SceneClient: spawn / move / remove / reset scene entities in Gazebo, Isaac Sim or MuJoCo through
simulation_interfaces (ADR 0002). The per-simulator differences come from sim_control.profiles.

Calls block the calling thread until the service answers, so the node must be spun by an executor in another thread
(a MultiThreadedExecutor, as world_reset_node does). A pose is (x, y, z, qx, qy, qz, qw) in the world frame.

  client = SceneClient(node, 'gz')
  client.spawn('box', 'model://trash_box', (1, 0, 0, 0, 0, 0, 1))   # spawns, or teleports a box already there
  client.set_pose('box', (2, 0, 0, 0, 0, 0, 1)); client.get_pose('box'); client.remove('box'); client.reset()
  client.set_paused(True)                                            # SetSimulationState paused / playing
  client.alias('robot_body', '/sobit_light/Geometry/base_footprint')  # explicit simulator ids for a scene name
  client.get_twist('box'); client.get_bounds('box'); client.exists('box')
"""
from threading import Event

from geometry_msgs.msg import Pose
from simulation_interfaces.msg import Bounds, Result, SimulationState, SpawnResult
from simulation_interfaces.srv import (DeleteEntity, GetEntities, GetEntityBounds, GetEntityState, ResetSimulation,
                                       SetEntityState, SetSimulationState, SpawnEntity)

from sobits_sim_worlds.sim_control import gz_native, profiles


def to_pose(pose):
    """(x, y, z[, qx, qy, qz, qw]) -> geometry_msgs/Pose (identity orientation when left out)."""
    x, y, z, *q = [float(v) for v in pose]
    msg = Pose()
    msg.position.x, msg.position.y, msg.position.z = x, y, z
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q if q else (0.0, 0.0, 0.0, 1.0)
    return msg


def from_pose(msg):
    p, o = msg.position, msg.orientation
    return (p.x, p.y, p.z, o.x, o.y, o.z, o.w)


class SceneClient:
    def __init__(self, node, sim, asset_root=None, prefix=None, callback_group=None, timeout_s=15.0):
        self.node = node
        self.profile = profiles.profile(sim, prefix)
        self.asset_root = asset_root
        self.timeout_s = timeout_s
        self._clients = {}
        self._cb = callback_group
        self._uris = {}       # name -> uri of everything this client spawned
        self._bodies = {}     # name -> rigid child prim moved instead of the root (Isaac)
        self._parked = {}     # name -> park slot (profiles that park on remove)
        self._gz_world = None  # world of the native set_pose (gz)
        self._alias = {}       # name -> (path, body): explicit simulator ids, see alias()

    # ------------------------------------------------------------------ plumbing
    def _client(self, srv_type, name):
        key = (srv_type, name)
        if key not in self._clients:
            self._clients[key] = self.node.create_client(srv_type, self.profile.service(name),
                                                         callback_group=self._cb)
        return self._clients[key]

    def _call(self, srv_type, name, request, timeout_s=None):
        """Response, or None when the service is missing or does not answer."""
        client = self._client(srv_type, name)
        if not client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().error('%s unavailable' % client.srv_name)
            return None
        done = Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s or self.timeout_s):
            self.node.get_logger().error('%s timed out' % client.srv_name)
            return None
        return future.result()

    def _entity(self, name):
        """Id of the body whose state is read and set."""
        if name in self._alias:
            return self._alias[name][1]
        return self.profile.entity(name, self._bodies.get(name))

    def _path(self, name):
        """Id of the whole entity (bounds, delete, membership)."""
        return self._alias[name][0] if name in self._alias else self.profile.entity(name)

    def _spawn_name(self, name):
        return self._alias[name][0].strip('/') if name in self._alias else name

    def alias(self, name, path, body=None):
        """Address a scene name by explicit simulator ids instead of the profile's naming: path for the entity
        (bounds, spawn name, delete), body for its state (poses, moves; defaults to path), e.g. an Isaac
        articulation link. An aliased entity always moves through set_entity_state, never the robot state service."""
        self._alias[name] = (path, body or path)

    def _log_failure(self, what, name, response):
        self.node.get_logger().error('%s %r: %s (result %d)' % (
            what, name, response.result.error_message, response.result.result))

    # ------------------------------------------------------------------ queries
    def entities(self):
        """Names of the entities in the simulation (top level, without Isaac's leading '/'); None on failure."""
        res = self._call(GetEntities, 'get_entities', GetEntities.Request())
        if res is None or res.result.result != Result.RESULT_OK:
            return None
        names = [e.lstrip('/') if self.profile.path_names else e for e in res.entities]
        return [n for n in names if '/' not in n]

    def _state(self, name):
        res = self._call(GetEntityState, 'get_entity_state', GetEntityState.Request(entity=self._entity(name)))
        if res is None or res.result.result != Result.RESULT_OK:
            return None
        return res.state

    def get_pose(self, name):
        """World pose of an entity, None when unknown."""
        state = self._state(name)
        return None if state is None else from_pose(state.pose)

    def get_twist(self, name):
        """((vx, vy, vz), (wx, wy, wz)) of an entity, None when unknown."""
        state = self._state(name)
        if state is None:
            return None
        lin, ang = state.twist.linear, state.twist.angular
        return (lin.x, lin.y, lin.z), (ang.x, ang.y, ang.z)

    def get_bounds(self, name):
        """World axis-aligned box ((min xyz), (max xyz)); None when unknown or not a box (Gazebo has no bounds)."""
        res = self._call(GetEntityBounds, 'get_entity_bounds', GetEntityBounds.Request(entity=self._path(name)), 5.0)
        if res is None or res.result.result != Result.RESULT_OK or res.bounds.type != Bounds.TYPE_BOX:
            return None
        a, b = res.bounds.points[0], res.bounds.points[1]
        return (a.x, a.y, a.z), (b.x, b.y, b.z)

    def exists(self, name):
        """True when the simulator lists the entity (any depth; '/cup' also matches a server listing 'cup')."""
        res = self._call(GetEntities, 'get_entities', GetEntities.Request(), 5.0)
        if res is None or res.result.result != Result.RESULT_OK:
            return False
        return self._path(name) in res.entities or self._spawn_name(name) in res.entities

    # ------------------------------------------------------------------ changes
    def set_pose(self, name, pose, missing_ok=False):
        """Teleport with zero velocity. Robots (entities this client did not spawn) go through the profile's robot
        state service when the simulator offers one."""
        robot = self.profile.robot_state_service
        via_robot = bool(robot and name not in self._uris and name not in self._alias
                         and self._client(SetEntityState, robot).wait_for_service(timeout_sec=1.0))
        return self._set_state(name, pose, robot if via_robot else 'set_entity_state', missing_ok)

    def _set_state(self, name, pose, service, missing_ok=False):
        if self.profile.native_set_pose:
            return self._set_native(name, pose, missing_ok)
        req = SetEntityState.Request(entity=self._entity(name))
        req.state.header.frame_id = 'world'
        req.state.pose = to_pose(pose)
        res = self._call(SetEntityState, service, req, 5.0)
        if res is None:
            return False
        if missing_ok and res.result.result == Result.RESULT_NOT_FOUND:
            return True
        if res.result.result != Result.RESULT_OK:
            self._log_failure('set_entity_state', req.entity, res)
            return False
        self._parked.pop(name, None)
        return True

    def register(self, name, uri):
        """Note a model this client manages, spawned now or by an earlier run: its moves address its rigid body
        (Isaac) and never the robot state service, and removing it when absent succeeds."""
        self._uris[name] = uri
        body = self.profile.moved_body(uri, self.asset_root)
        if body:
            self._bodies[name] = body

    def _set_native(self, name, pose, missing_ok):
        try:
            self._gz_world = self._gz_world or gz_native.world()
            ok = gz_native.set_pose(self._entity(name), pose, self._gz_world)
        except RuntimeError as e:
            self.node.get_logger().error('set_pose %r: %s' % (name, e))
            return False
        if ok:
            self._parked.pop(name, None)
            return True
        if missing_ok and self._spawn_name(name) not in (self.entities() or (self._spawn_name(name),)):
            return True
        self.node.get_logger().error('/world/%s/set_pose %r failed' % (self._gz_world, name))
        return False

    def spawn(self, name, uri, pose, resource_string=''):
        """Spawn the model (from uri, or from resource_string, e.g. an SDF document, when given), or teleport it
        when the name is already taken (also a parked entity)."""
        self.register(name, uri)
        if name in self._parked:
            return self.set_pose(name, pose)
        req = SpawnEntity.Request(name=self._spawn_name(name), allow_renaming=False, resource_string=resource_string,
                                  uri='' if resource_string else self.profile.resolve_uri(uri, self.asset_root))
        req.initial_pose.header.frame_id = 'world'
        req.initial_pose.pose = to_pose(pose)
        res = self._call(SpawnEntity, 'spawn_entity', req)
        if res is None:
            return False
        code = res.result.result
        if code == Result.RESULT_OK:
            return True
        taken = code == SpawnResult.NAME_NOT_UNIQUE or (
            self.profile.taken_by_failure and code == Result.RESULT_OPERATION_FAILED
            and self._spawn_name(name) in (self.entities() or ()))
        if taken:
            return self.set_pose(name, pose)
        self._log_failure('spawn_entity', name, res)
        return False

    def remove(self, name):
        """Take an entity out of the scene: delete it, or park it off the arena where the profile says so.
        Removing an entity that is not there succeeds."""
        if self.profile.park_on_remove:  # objects only: never through the robot state service
            if name not in self._uris and self._spawn_name(name) not in (self.entities() or ()):
                return True
            slot = self._parked.get(name, len(self._parked))
            ok = self._set_state(name, profiles.park_pose(slot) + (0.0, 0.0, 0.0, 1.0), 'set_entity_state',
                                 missing_ok=True)
            if ok:
                self._parked[name] = slot
            return ok
        res = self._call(DeleteEntity, 'delete_entity', DeleteEntity.Request(entity=self._path(name)))
        if res is None:
            return False
        if res.result.result in (Result.RESULT_OK, Result.RESULT_NOT_FOUND):
            return True
        names = self.entities()
        # Gazebo: a missing entity fails with OPERATION_FAILED
        if names is not None and self._spawn_name(name) not in names:
            return True
        self._log_failure('delete_entity', name, res)
        return False

    def set_paused(self, paused):
        """Pause or play the simulation (SetSimulationState)."""
        state = SimulationState.STATE_PAUSED if paused else SimulationState.STATE_PLAYING
        req = SetSimulationState.Request(state=SimulationState(state=state))
        res = self._call(SetSimulationState, 'set_simulation_state', req, 10.0)
        if res is None or res.result.result != Result.RESULT_OK:
            if res is not None:
                self._log_failure('set_simulation_state', 'paused' if paused else 'playing', res)
            return False
        return True

    def reset(self):
        """Reset the simulation to its initial state (Gazebo: the world file, so spawned models go away;
        MuJoCo: the keyframe home)."""
        req = ResetSimulation.Request(scope=ResetSimulation.Request.SCOPE_DEFAULT)
        res = self._call(ResetSimulation, 'reset_simulation', req, 30.0)
        if res is None or res.result.result != Result.RESULT_OK:
            if res is not None:
                self._log_failure('reset_simulation', '', res)
            return False
        self._parked.clear()
        return True
