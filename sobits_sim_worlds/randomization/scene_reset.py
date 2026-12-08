"""SceneResetter (ADR 0003): a scene preset sampled by WorldResetter and placed through SceneClient (ADR 0002).

A model with a uri is spawned the first time (teleported when the simulator already has it), teleported afterwards;
models outside the drawn preset are removed (Gazebo deletes, Isaac Sim / MuJoCo park). A model with on_surface: stands on a
furniture surface: its pose is taken from where that furniture is at the reset. Blocking like SceneClient: spin
the node in another thread.

A preset with a random: block (worldgen.placement) draws a new set of random objects at every reset (with its seed,
the same set every time), on the furniture where the simulator has it now; they are placed after the preset's
models, which they keep clear of. The random objects of the previous reset that are not drawn again, or are drawn
under the same name with another uri, are removed first (and spawned again). Presets without random: are sampled
exactly as before (the random draws of WorldResetter do not change).

A model with static: true (a person of a GPSR task) is spawned static in Gazebo (an SDF with <static>, for a
model:// uri); Isaac Sim and MuJoCo spawn it as its asset is (MuJoCo's pool bodies are free bodies).

  resetter = SceneResetter(node, 'gz', spec.load('sobit_home'), callback_group=cb)
  result = resetter.reset('can_on_shelf')          # ResetResult(success, message, models_reset, models_placed)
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
        self._static = {e['name'] for d in scene.presets.values() for e in d['models'] + d['pool'] if e.get('static')}
        self._spawned = set()
        self._random = {}  # name -> uri of the random objects of the last reset
        for name, uri in self._uris.items():  # models a previous run spawned move as objects too
            self.client.register(name, uri)
        self._scene = scene.resetter_scene()
        self._resetter = WorldResetter(self._scene, self._place, logger=self._logger,
                                       max_placement_tries=max_placement_tries, remove_fn=self._remove,
                                       frame_fn=self._frame)

    def reset(self, preset=''):
        """Sample and place a preset ('' = the scene's active_preset, else 'default')."""
        name = self.effective_preset(preset)
        data = self.scene.presets.get(name)
        drawn = []
        if isinstance(data, dict) and 'random' in data:
            try:
                drawn = self.scene.random_entries(name, live_fn=self._live)
            except Exception as exc:  # a bad random: block, or no room
                return ResetResult(False, 'Preset {!r}: random objects: {}'.format(name, exc))
        new = {e['name']: e['uri'] for e in drawn}
        for old, uri in list(self._random.items()):
            if new.get(old) != uri:  # not drawn again, or another object under that name: removed (and respawned)
                self._remove(old)
                if old not in new:
                    self._uris.pop(old, None)
        for e in drawn:
            self._uris[e['name']] = e['uri']
        self._random = new
        presets = self.scene.presets
        if drawn:  # placed after the preset's models (no randomize: they draw nothing from WorldResetter's random)
            presets = dict(presets, **{name: dict(data, models=list(data['models']) + drawn)})
        self._scene['presets'] = presets
        return self._resetter.reset(name)

    def effective_preset(self, preset=''):
        return preset or self.scene.active_preset or 'default'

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
