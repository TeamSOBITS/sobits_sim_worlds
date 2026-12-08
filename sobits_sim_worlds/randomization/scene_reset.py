"""SceneResetter (ADR 0003): a scene preset sampled by WorldResetter and placed through SceneClient (ADR 0002).

A model with a uri is spawned the first time (teleported when the simulator already has it), teleported afterwards;
models outside the drawn preset are removed (Gazebo deletes, Isaac Sim / MuJoCo park). A model with on_surface: stands on a
furniture surface: its pose is taken from where that furniture is at the reset. Blocking like SceneClient: spin
the node in another thread.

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
        self.client = client or SceneClient(node, sim, asset_root=asset_root, callback_group=callback_group)
        self._uris = scene.uris()
        self._spawned = set()
        for name, uri in self._uris.items():  # models a previous run spawned move as objects too
            self.client.register(name, uri)
        self._resetter = WorldResetter(scene.resetter_scene(), self._place, logger=node.get_logger(),
                                       max_placement_tries=max_placement_tries, remove_fn=self._remove,
                                       frame_fn=self._frame)

    def reset(self, preset=''):
        """Sample and place a preset ('' = the scene's active_preset, else 'default')."""
        return self._resetter.reset(preset)

    def effective_preset(self, preset=''):
        return preset or self.scene.active_preset or 'default'

    def _frame(self, on):
        """The surface a model stands on, where its furniture is now (the simulator's pose of it; the world layout's
        when the simulator does not know the furniture by that name)."""
        return self.scene.frame(on, live=self.client.get_pose(on['model']))

    def _place(self, name, x, y, z, qx, qy, qz, qw):
        pose = (x, y, z, qx, qy, qz, qw)
        uri = self._uris.get(name)
        if uri and name not in self._spawned:
            ok = self.client.spawn(name, uri, pose)
            if ok:
                self._spawned.add(name)
            return ok
        return self.client.set_pose(name, pose)

    def _remove(self, name):
        self._spawned.discard(name)
        return self.client.remove(name)
