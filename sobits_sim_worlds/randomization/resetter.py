"""
Scene-reset sampling, no ROS imports (ADR 0003; moved from sobits_vla_common.world_reset, behaviour unchanged).

WorldResetter walks a scene dict (scene.spec.Scene.resetter_scene()) and
teleports each listed model via an injected set_pose_fn. Poses carry RPY;
the quaternion simulators want is derived here. Each pose field may be given a
randomize [lo, hi] range, sampled per reset.

A preset may also carry a `pool`: candidate models of which `pool_count`
[lo, hi] are drawn per reset and placed like `models`. Undrawn spawned (uri)
models, and those of other presets, are removed via remove_fn: objects resting
on the floor cost real-time factor (4 coincident ground planes).

A model with `on_surface: {model, surface}` gives its pose and randomize ranges from the centre of that furniture surface:
frame_fn(on) returns the surface's frame {x, y, z, yaw} in the world at this reset, and the drawn pose is turned
into a world pose before the overlap check (the draws themselves are the same as for a world pose).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import random
from typing import Any, Callable, Dict, List, Optional

from sobits_sim_worlds.geometry import POSE_FIELDS, in_frame, quat_from_rpy
from sobits_sim_worlds.randomization import clearance



SetPoseFn = Callable[[str, float, float, float, float, float, float, float], bool]
RemoveFn = Callable[[str], bool]



def rpy_to_quat(roll: float, pitch: float, yaw: float):
    """(roll, pitch, yaw) in radians -> quaternion (x, y, z, w)."""
    return quat_from_rpy(roll, pitch, yaw)


@dataclass
class ResetResult:
    success: bool
    message: str
    models_reset: List[str] = field(default_factory=list)
    # Models placed in the scene this reset (fixed + drawn pool), removed ones excluded.
    models_placed: List[str] = field(default_factory=list)


class WorldResetter:
    """
    Applies a scene preset's model poses via an injected teleport function.

    ``set_pose_fn`` is injected so randomization.scene_reset can place through SceneClient and tests can pass a
    recording stub instead.
    """

    def __init__(
        self,
        scene: Dict[str, Any],
        set_pose_fn: SetPoseFn,
        logger: Optional[Any] = None,
        max_placement_tries: int = 100,
        remove_fn: Optional[RemoveFn] = None,
        frame_fn: Optional[Callable[[Dict[str, Any]], Dict[str, float]]] = None,
    ) -> None:
        self._scene = scene
        self._set_pose_fn = set_pose_fn
        self._remove_fn = remove_fn
        self._frame_fn = frame_fn
        self._logger = logger
        self._max_tries = max(1, int(max_placement_tries))

    def reset(self, preset: str = '') -> ResetResult:
        """
        Apply the given preset's model poses (or the scene's active preset).

        An empty ``preset`` falls back to the scene's ``active_preset``, then
        to 'default'. Callers that do not set the field therefore follow the
        config rather than being pinned to 'default'.

        Every listed model is teleported with both position and orientation.
        Returns a ResetResult; never raises on a bad preset, a missing model
        field, or a per-model teleport failure.
        """
        presets = self._scene.get('presets')
        if not isinstance(presets, dict) or not presets:
            return ResetResult(False, 'Scene has no presets defined.')

        preset_name = preset or self._scene.get('active_preset') or 'default'
        preset_data = presets.get(preset_name)
        if preset_data is None:
            return ResetResult(
                False, 'Unknown preset {!r}.'.format(preset_name)
            )

        models = preset_data.get('models') if isinstance(preset_data, dict) else None
        if not isinstance(models, list):
            return ResetResult(
                False, 'Preset {!r} has no model list.'.format(preset_name)
            )

        drawn, to_remove = self._draw_pool(preset_name, preset_data)

        # Sample every pose first so overlaps can be rejected before anything
        # is teleported -- a mid-list clash would otherwise need a rollback.
        placed: List[tuple] = []
        plan: List[tuple] = []
        frames: Dict[tuple, Any] = {}   # (model, surface) -> frame, looked up once per reset
        unplaced: List[str] = []
        for entry in list(models) + drawn:
            if not isinstance(entry, dict) or 'name' not in entry or 'pose' not in entry:
                self._warn('Skipping malformed model entry: {!r}'.format(entry))
                continue
            name = str(entry['name'])
            pose = entry['pose']
            if not isinstance(pose, dict):
                self._warn('Skipping {!r}: pose is not a mapping.'.format(name))
                continue

            frame = None
            if entry.get('on'):
                frame = self._frame_of(name, entry['on'], frames)
                if frame is None:
                    unplaced.append(name)
                    continue
            sampled = self._sample_clear_pose(name, entry, placed, frame)
            placed.append((sampled['x'], sampled['y'], self._radius_of(entry)))
            plan.append((name, sampled))
        placed_names = [name for name, _ in plan]

        reset_names: List[str] = []
        failed_names: List[str] = list(unplaced)
        self._remove_models(to_remove)
        for name, sampled in plan:
            x, y, z = sampled['x'], sampled['y'], sampled['z']
            qx, qy, qz, qw = rpy_to_quat(sampled['roll'], sampled['pitch'], sampled['yaw'])
            try:
                ok = self._set_pose_fn(name, x, y, z, qx, qy, qz, qw)
            except Exception as exc:
                self._warn('set_pose_fn raised for {!r}: {}'.format(name, exc))
                ok = False

            if ok:
                reset_names.append(name)
            else:
                failed_names.append(name)

        if failed_names:
            return ResetResult(
                False,
                'Failed to reset: {}'.format(', '.join(failed_names)),
                models_reset=reset_names, models_placed=placed_names,
            )
        msg = 'Reset {} model(s) in preset {!r}.'.format(len(reset_names), preset_name)
        if preset_data.get('pool'):
            msg += ' Placed: {}.'.format(', '.join(placed_names))
        return ResetResult(
            True, msg, models_reset=reset_names, models_placed=placed_names,
        )

    def _remove_models(self, names: List[str]) -> None:
        """Remove (gz) or park (Isaac) models outside this reset; no-op without remove_fn."""
        if self._remove_fn is None:
            return
        for name in names:
            try:
                self._remove_fn(name)
            except Exception as exc:
                self._warn('remove_fn raised for {!r}: {}'.format(name, exc))

    def _draw_pool(self, preset_name: str, preset_data: Dict[str, Any]) -> tuple:
        """
        Draw pool_count [lo, hi] models from the preset's pool.

        Returns (drawn entries, names to remove): undrawn pool models and other
        presets' models, both only when spawned from a uri (else not respawnable).
        """
        pool = [e for e in preset_data.get('pool') or []
                if isinstance(e, dict) and 'name' in e and 'pose' in e]
        drawn = pool
        if pool and preset_data.get('pool_count'):
            lo, hi = sorted(int(b) for b in preset_data['pool_count'])
            count = random.randint(max(0, lo), min(len(pool), hi))
            drawn = random.sample(pool, count)
        keep = {e.get('name') for e in list(preset_data.get('models') or []) + drawn
                if isinstance(e, dict)}
        to_remove: List[str] = []
        for other in self._scene['presets'].values():
            if not isinstance(other, dict):
                continue
            for e in list(other.get('models') or []) + list(other.get('pool') or []):
                if (isinstance(e, dict) and e.get('uri') and e.get('name') not in keep
                        and e['name'] not in to_remove):
                    to_remove.append(e['name'])
        return drawn, to_remove

    @staticmethod
    def _radius_of(entry: Dict[str, Any]) -> float:
        """Clearance radius (m) for overlap checks. 0 = never blocks anything."""
        try:
            return max(0.0, float(entry.get('radius', 0.0)))
        except (TypeError, ValueError):
            return 0.0

    def _frame_of(self, name: str, on: Dict[str, Any], frames: Dict[tuple, Any]):
        """The world frame of the surface a model stands on (None, warned, when it cannot be found)."""
        key = (on.get('model'), on.get('surface'))
        if key not in frames:
            try:
                if self._frame_fn is None:
                    raise RuntimeError('this resetter was given no frame_fn')
                frames[key] = self._frame_fn(on)
            except Exception as exc:
                self._warn('{!r}: on {} -- {}'.format(name, on, exc))
                frames[key] = None
        return frames[key]

    def _sample_clear_pose(
        self, name: str, entry: Dict[str, Any], placed: List[tuple], frame: Optional[Dict[str, float]] = None
    ) -> Dict[str, float]:
        """
        Sample a pose whose radius does not overlap an already-placed model.

        Redraws up to max_placement_tries, then gives up and returns the last
        sample: a slightly overlapping scene beats refusing to reset at all.
        Models with radius 0, or with nothing to randomize, pass through.
        """
        pose = entry['pose']
        randomize = entry.get('randomize')
        radius = self._radius_of(entry)
        def draw():
            sampled = self._sample_pose(pose, randomize)
            return in_frame(frame, sampled) if frame else sampled

        if not isinstance(randomize, dict) or radius <= 0.0:
            return draw()

        sampled, tries = clearance.sample_clear(
            draw, lambda p: (p['x'], p['y']),
            radius, placed, self._max_tries,
        )
        if tries is None:
            self._warn(
                '{!r}: no clear placement in {} tries -- accepting an overlap. '
                'Widen its randomize range or shrink radius.'.format(
                    name, self._max_tries
                )
            )
        elif tries > 1:
            self._warn('{!r} placed after {} redraw(s).'.format(name, tries - 1))
        return sampled

    @staticmethod
    def _sample_pose(
        pose: Dict[str, Any], randomize: Optional[Dict[str, Any]]
    ) -> Dict[str, float]:
        """Nominal pose plus a per-field uniform offset. Orientation is RPY."""
        sampled = {f: float(pose.get(f, 0.0)) for f in POSE_FIELDS}
        if not isinstance(randomize, dict):
            return sampled
        for key in POSE_FIELDS:
            if key in randomize:
                sampled[key] += WorldResetter._sample_offset(randomize[key])
        return sampled

    @staticmethod
    def _sample_offset(bounds: Any) -> float:
        lo, hi = float(bounds[0]), float(bounds[1])
        if lo > hi:
            lo, hi = hi, lo
        return random.uniform(lo, hi)

    def _warn(self, msg: str) -> None:
        if self._logger is not None:
            self._logger.warning(msg)
