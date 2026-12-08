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


GAMMA = 2.2


def displayed(rgb):
    """The colour Gazebo shows for a <background> rgb: it takes the value as linear and gamma-encodes the image
    (measured: 0.8 0.85 0.9 is drawn as 0.906 0.929 0.953). A renderer that draws a colour as written (MuJoCo's
    skybox) needs this one."""
    return tuple(round(max(0.0, min(1.0, v)) ** (1.0 / GAMMA), 4) for v in rgb)


# Isaac Sim draws the sky from a dome light through its tone mapping, which darkens and greys a bright colour: the
# dome needs more than the sky value to show the colour Gazebo shows. Gains measured in Isaac Sim 6.1 at dome
# intensity 600 for the default sky: 0.3 0.55 0.85 as the dome is drawn 0.52 0.69 0.79, and 0.377 0.787 2.24 is
# drawn 0.583 0.769 0.925 (Gazebo: 0.584 0.769 0.929). The brighter, bluer dome also lights the scene (the user,
# 2026-12-08: accepted). For another sky colour the gains are an approximation.
ISAAC_DOME_GAIN = (1.257, 1.431, 2.635)


def isaac_dome(rgb):
    """Colour of Isaac Sim's sky dome light that shows the sky colour rgb as Gazebo shows it."""
    return tuple(round(v * g, 4) for v, g in zip(rgb, ISAAC_DOME_GAIN))
