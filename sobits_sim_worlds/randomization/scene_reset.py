"""SceneResetter (ADR 0003): a task sampled by WorldResetter and placed through SceneClient (ADR 0002).

A model with a uri is spawned the first time (teleported when the simulator already has it), teleported afterwards;
pool models not drawn are removed (Gazebo deletes, Isaac Sim / MuJoCo park). A model with on_surface: stands on a
furniture surface: its pose is taken from where that furniture is at the reset. Blocking like SceneClient: spin
the node in another thread.

A task with a random: block (worldgen.placement) draws a new set of random objects at every reset (with its seed,
the same set every time), on the furniture where the simulator has it now; they are placed after the task's
models, which they keep clear of. A random object is named <prefix>_<model>_<n>, so an entity keeps its model; the
random objects of the previous reset that are not drawn again are removed first (Gazebo deletes, Isaac Sim parks).
MuJoCo cannot add objects to a running scene: there a reset re-draws among the random objects compiled into it. Tasks
without random: are sampled exactly as before (the random draws of WorldResetter do not change).

A model with static: true (a person of a GPSR task) is spawned static in Gazebo (an SDF with <static>, for a
model:// uri); Isaac Sim and MuJoCo spawn it as its asset is (MuJoCo's pool bodies are free bodies).

  resetter = SceneResetter(node, 'gz', spec.load('sobits_vla_common/sobit_home_can_on_shelf'), callback_group=cb)
  result = resetter.reset()          # ResetResult(success, message, models_reset, models_placed)
  result = resetter.clear()          # the task's objects removed (models, pool and random ones with a uri)
"""
from sobits_sim_worlds.randomization.resetter import ResetResult, WorldResetter
from sobits_sim_worlds.sim_control.scene_client import SceneClient

__all__ = ['ResetResult', 'SceneResetter']


class SceneResetter:
    def __init__(self, node, sim, scene, asset_root=None, callback_group=None, max_placement_tries=100,
                 client=None):
        self.scene = scene
        self.sim = sim
        self.client = client or SceneClient(node, sim, asset_root=asset_root, callback_group=callback_group)
        self._logger = node.get_logger()
        self._uris = scene.uris()
        self._static = {e['name'] for e in scene.models + scene.pool if e.get('static')}
        self._spawned = set()
        self._random = {}  # name -> uri of the random objects of the last reset
        for name, uri in self._uris.items():  # models a previous run spawned move as objects too
            self.client.register(name, uri)
        self._scene = scene.resetter_scene()
        self._resetter = WorldResetter(self._scene, self._place, logger=self._logger,
                                       max_placement_tries=max_placement_tries, remove_fn=self._remove,
                                       frame_fn=self._frame)

    def reset(self):
        """Sample and place the task."""
        drawn = []
        if self.scene.random is not None:
            try:
                drawn = self.scene.random_entries(live_fn=self._live, names=self._compiled(self.scene.random))
            except Exception as exc:  # a bad random: block, or no room
                return ResetResult(False, 'Task {!r}: random objects: {}'.format(self.scene.name, exc))
        new = {e['name']: e['uri'] for e in drawn}
        for old in list(self._random):
            if old not in new:  # not drawn again (a name says its model: it never comes back as another object)
                self._remove(old)
                self._uris.pop(old, None)
        for e in drawn:
            self._uris[e['name']] = e['uri']
        self._random = new
        # placed after the task's models (no randomize: they draw nothing from WorldResetter's random)
        self._scene['models'] = list(self.scene.models) + drawn
        return self._resetter.reset()

    def clear(self):
        """Remove the task's objects: every model with a uri (models, pool, and the random objects of the last
        reset or of a launch with task:=). Models without a uri (the robot, furniture) stay. Gazebo deletes, Isaac
        Sim / MuJoCo park. ResetResult: models_reset lists the removed ones."""
        if self.scene.random is not None:
            try:
                self._compiled(self.scene.random)  # the random objects a launch put there are known too
            except RuntimeError:  # MuJoCo without any: nothing random to remove
                pass
        names = [n for n in self._uris if n not in self._random] + list(self._random)
        removed, failed = [], []
        for name in names:
            (removed if self._remove(name) else failed).append(name)
        for name in list(self._random):
            self._uris.pop(name, None)
        self._random = {}
        if failed:
            return ResetResult(False, 'Failed to remove: {}'.format(', '.join(failed)), models_reset=removed)
        return ResetResult(True, 'Removed {} model(s) of task {!r}.'.format(len(removed), self.scene.name),
                           models_reset=removed)

    def _compiled(self, block):
        """The random objects the simulator already has ({uri: [entity names]}: from a launch with world_task:=, or
        an earlier run): those this reset does not draw are removed. Returned for MuJoCo only, which cannot add
        objects to a running scene: there a reset re-draws among the objects compiled into it (None elsewhere: any
        catalogue object may be drawn and is spawned)."""
        from sobits_sim_worlds.worldgen import placement
        prefix = block.get('prefix', placement.DEFAULT_PREFIX) if isinstance(block, dict) else placement.DEFAULT_PREFIX
        there = list(self.client.entities() or ())
        there += list(getattr(self.client, 'world_models', dict)())  # Isaac Sim lists a world file's models apart
        names = placement.entity_uris(there, prefix)
        for uri, found in names.items():
            for name in found:
                if name not in self._uris:
                    self.client.register(name, uri)
                self._random.setdefault(name, uri)
                self._uris.setdefault(name, uri)
        if self.sim != 'mujoco':
            return None
        if not names:
            raise RuntimeError('the MuJoCo scene has no %s_<model>_<n> objects: launch it with world_task:=<task> '
                               '(or scene_objects)' % prefix)
        return names

    def _live(self, model):
        """Where the simulator has a furniture model now, None when it does not know it (the layout's pose then)."""
        getter = getattr(self.client, 'get_pose', None)
        return getter(model) if getter else None

    def _frame(self, on):
        """The surface a model stands on, where its furniture is now (the simulator's pose of it; the world layout's
        when the simulator does not know the furniture by that name)."""
        return self.scene.frame(on, live=self._live(on['model']))

    def _place(self, name, x, y, z, qx, qy, qz, qw):
        pose = (x, y, z, qx, qy, qz, qw)
        uri = self._uris.get(name)
        if uri and name not in self._spawned:
            ok = self._spawn(name, uri, pose)
            if ok:
                self._spawned.add(name)
            return ok
        return self.client.set_pose(name, pose)

    def _spawn(self, name, uri, pose):
        if name in self._static and self.sim == 'gz' and uri.startswith('model://'):
            from sobits_sim_worlds.worldgen.runtime import build_spawn_sdf
            return self.client.spawn(name, uri, pose, resource_string=build_spawn_sdf(uri, name, is_static=True))
        return self.client.spawn(name, uri, pose)

    def _remove(self, name):
        self._spawned.discard(name)
        return self.client.remove(name)
