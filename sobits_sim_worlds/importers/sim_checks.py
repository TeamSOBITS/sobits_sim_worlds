"""Load checks of a built model, shared by the on-demand importers (SimReady, ToxSam): numpy; mujoco for check_mjcf,
the gz CLI for check_sdf (each reports instead of failing when its tool is missing)."""
import shutil
import subprocess

import numpy as np


def check_mjcf(path, seconds=2.0):
    """'ok' when the model compiles and a drop onto a floor settles; else 'failed: <reason>'."""
    try:
        import mujoco
    except ImportError:
        return 'failed: mujoco not installed in the importer python'
    scene = ('<mujoco><include file="%s"/><worldbody><geom name="_check_floor" type="plane" size="2 2 0.1"/>'
             '</worldbody></mujoco>' % path.name)
    tmp = path.parent / '_drop_check.xml'
    try:
        tmp.write_text(scene)
        model = mujoco.MjModel.from_xml_path(str(tmp))
        data = mujoco.MjData(model)
        data.qpos[2] = 0.3
        steps = int(seconds / model.opt.timestep)
        for _ in range(steps):
            mujoco.mj_step(model, data)
        if not np.all(np.isfinite(data.qpos)):
            return 'failed: simulation diverged'
        if abs(data.qvel[:3]).max() > 0.05:
            return 'failed: still moving after %.1f s (%.3f m/s)' % (seconds, abs(data.qvel[:3]).max())
        if data.qpos[2] < -0.01:
            return 'failed: fell through the floor'
        return 'ok'
    except Exception as exc:  # compile errors are ValueError; keep any other reason too
        return 'failed: %s' % str(exc).splitlines()[0][:200]
    finally:
        tmp.unlink(missing_ok=True)


def check_sdf(path):
    gz = shutil.which('gz')
    if not gz:
        return 'ok (unchecked: no gz)'
    proc = subprocess.run([gz, 'sdf', '-k', str(path)], capture_output=True, text=True)
    out = (proc.stdout + proc.stderr).strip()
    return 'ok' if proc.returncode == 0 and 'Valid' in out else 'failed: gz sdf -k: %s' % out[-300:]
