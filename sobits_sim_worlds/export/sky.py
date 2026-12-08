"""The sky colour of a world, the same in every simulator: the <scene><background> of its SDF, which
worlds/include/world_common.xacro writes (its sky parameter). Gazebo draws it as the background; the exports copy it
to the MJCF (a flat skybox, export.mjcf_postprocess) and to the USD (the sky DomeLight, export.usd_postprocess)."""
import xml.etree.ElementTree as ET


def background_of(sdf_path):
    """(r, g, b) of the <scene><background> of a world SDF; None for a model, or a world without one."""
    try:
        text = ET.parse(str(sdf_path)).getroot().findtext('world/scene/background')
    except (OSError, ET.ParseError):
        return None
    if not text:
        return None
    vals = [float(v) for v in text.split()]
    return tuple(vals[:3]) if len(vals) >= 3 else None
