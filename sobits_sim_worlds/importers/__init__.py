"""Models built on first use from a scheme uri: simready:// (ADR 0004), toxsam:// (ADR 0005), primitive://, real2sim://.

on_demand(uri) names the importer of a uri; ensure(uri, sim, asset_root) gives the file simulator `sim` loads, built
into <asset root>/<scheme>/ when missing. Every scene, layout and spawn path goes through these two.
"""


def _importers():
    from sobits_sim_worlds.importers import primitive, real2sim, simready, toxsam
    return ((simready, simready.is_simready), (toxsam, toxsam.is_toxsam), (primitive, primitive.is_primitive),
            (real2sim, real2sim.is_real2sim))


def on_demand(uri):
    """The importer module that builds this uri on first use, else None."""
    if not isinstance(uri, str) or '://' not in uri:
        return None
    return next((imp for imp, match in _importers() if match(uri)), None)


def ensure(uri, sim, asset_root=None):
    """Path of the file `sim` loads for an on-demand uri (asset_root: $SOBITS_SIM_ASSET_ROOT or export/)."""
    importer = on_demand(uri)
    if importer is None:
        raise ValueError('not an on-demand uri: %r' % (uri,))
    return importer.ensure(uri, sim, asset_root)
