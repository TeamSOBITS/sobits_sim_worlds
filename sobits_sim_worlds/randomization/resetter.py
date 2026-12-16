"""
Scene-reset sampling, no ROS imports (ADR 0003; moved from sobits_vla_common.world_reset, behaviour unchanged).

WorldResetter walks a scene dict (scene.spec.Scene.resetter_scene()) and
teleports each listed model via an injected set_pose_fn. Poses carry RPY;
the quaternion simulators want is derived here. Each pose field may be given a
randomize [lo, hi] range, sampled per reset.

A task may also carry a `pool`: candidate models of which `pool_count`
[lo, hi] are drawn per reset and placed like `models`. Undrawn spawned (uri)
pool models are removed via remove_fn: objects resting on the floor cost
real-time factor (4 coincident ground planes).

A model with `on_surface: {model, surface}` gives its pose and randomize ranges from the centre of that furniture surface:
frame_fn(on) returns the surface's frame {x, y, z, yaw} in the world at this reset, and the drawn pose is turned
into a world pose before the overlap check (the draws themselves are the same as for a world pose). With
`surfaces` (spec: a list under on_surface.surface) one of them is drawn per reset.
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
    Applies a task's model poses via an injected teleport function.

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

    def reset(self) -> ResetResult:
        """
        Apply the task's model poses (scene dict: {task, models, pool[, pool_count]}).

        Every listed model is teleported with both position and orientation.
        Returns a ResetResult; never raises on a missing model field or a
        per-model teleport failure.
        """
        data = self._scene if isinstance(self._scene, dict) else {}
        task = data.get('task') or 'task'
        models = data.get('models')
        if not isinstance(models, list):
            return ResetResult(
                False, 'Task {!r} has no model list.'.format(task)
            )

        drawn, to_remove = self._draw_pool(data)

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
                on = entry['on']
                if on.get('surfaces'):
                    on = dict(on, surface=random.choice(on['surfaces']))
                frame = self._frame_of(name, on, frames)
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
        msg = 'Reset {} model(s) of task {!r}.'.format(len(reset_names), task)
        if data.get('pool'):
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

    def _draw_pool(self, data: Dict[str, Any]) -> tuple:
        """
        Draw pool_count [lo, hi] models from the task's pool.

        Returns (drawn entries, names to remove): the undrawn pool models, only
        when spawned from a uri (else not respawnable).
        """
        pool = [e for e in data.get('pool') or []
                if isinstance(e, dict) and 'name' in e and 'pose' in e]
        drawn = pool
        if pool and data.get('pool_count'):
            lo, hi = sorted(int(b) for b in data['pool_count'])
            count = random.randint(max(0, lo), min(len(pool), hi))
            drawn = random.sample(pool, count)
        keep = {e.get('name') for e in list(data.get('models') or []) + drawn
                if isinstance(e, dict)}
        to_remove: List[str] = []
        for e in list(data.get('models') or []) + list(data.get('pool') or []):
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
