"""The physics step of a world, the same in every simulator: the <physics><max_step_size> of its SDF, which
worlds/include/world_common.xacro writes. Gazebo steps at it; the exports copy it to the MJCF (<option timestep>,
export.mjcf_postprocess) and to the USD (physxScene:timeStepsPerSecond, export.usd_postprocess)."""
import xml.etree.ElementTree as ET


def step_of(sdf_path):
    """max_step_size (s) of a world SDF's <physics>; None for a model, or a world without one."""
    try:
        text = ET.parse(str(sdf_path)).getroot().findtext('world/physics/max_step_size')
    except (OSError, ET.ParseError):
        return None
    return float(text) if text and float(text) > 0 else None
