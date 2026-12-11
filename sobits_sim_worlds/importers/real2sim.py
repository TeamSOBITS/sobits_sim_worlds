"""real2sim://<name> models on demand (ADR 0005 pattern): AIRoA yubi-real2sim's cup, plate and room (Apache-2.0).

  real2sim://cup, real2sim://plate   real2sim's robosuite_env/assets/<name>.xml: textured visual, convex collision
                                     parts, per-part contact, and the mass / inertia MuJoCo compiles from it (as in the
                                     SOBIT HOME cup -> plate run_01)
  real2sim://room                    the visual-only background baked from real2sim's 3DGS room (<asset
                                     root>/_staging_cup_plate) and the lights its look was tuned under

Built on first use by scripts/import_real2sim.py (importers/real2sim_build.py) into <asset root>/real2sim/<name>/
(Gazebo model.sdf, Isaac <name>.usda, MuJoCo <name>.xml); real2sim's assets come from $SOBITS_REAL2SIM_ASSETS (default
~/airoa0/real2sim/repo/robosuite_env/assets). Nothing is re-hosted.
"""
from sobits_sim_worlds.importers.cache import PKG, SIMS, Importer  # noqa: F401  (SIMS: re-exported)

SCHEME = 'real2sim://'
SCRIPT = PKG / 'scripts' / 'import_real2sim.py'
BUILDER = 2  # 2: collision OBJs with normals (gz)
MODELS = {
    'cup': {'kind': 'object', 'source': 'cup.xml'},
    'plate': {'kind': 'object', 'source': 'plate.xml'},
    'room': {'kind': 'room', 'source': '_staging_cup_plate'},
}
IMPORTER = Importer(SCHEME, 'real2sim', None, SCRIPT, ('kind', 'source'), BUILDER, 'SOBITS_REAL2SIM_ROOT',
                    'SOBITS_REAL2SIM_PYTHON', table=MODELS)

is_real2sim = IMPORTER.is_uri
parse_uri = IMPORTER.parse_uri
sim_file = IMPORTER.sim_file
cache_root = IMPORTER.cache_root
ensure = IMPORTER.ensure
