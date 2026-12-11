"""Models built on first use from a <scheme>://<name> uri (ADR 0005): the cache and rebuild logic that toxsam://
and real2sim:// share.

An importer has its recipes (config/<x>_assets.yaml, one entry per name, or a fixed table in code), a builder script
run in a venv that has the heavy dependencies, and a cache with one folder per model:

  <cache>/<name>/model.sdf       Gazebo
  <cache>/<name>/<name>.usda     Isaac Sim
  <cache>/<name>/<name>.xml      MuJoCo
  <cache>/<name>/<x>.json        the recipe it was built from and the status per simulator ('ok' or 'failed: ...')

ensure() rebuilds a model when its recipe (or the builder version) changed or a file is missing. Stdlib + PyYAML.
"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

SIMS = ('isaac', 'mujoco', 'gz')
PKG = Path(__file__).resolve().parents[2]
_NAME_RE = re.compile(r'^[a-z0-9][a-z0-9_]*$')  # cache entries starting with _ are downloads


class Importer:
    def __init__(self, scheme, label, manifest, script, recipe_fields, builder, root_env, python_env, table=None):
        self.scheme = scheme                      # e.g. 'toxsam://'
        self.label = label                        # e.g. 'ToxSam', for messages
        self.kind = scheme[:-len('://')]          # cache folder and status file name
        self.manifest, self.script = (Path(manifest) if manifest else None), Path(script)
        self.table = table                        # recipes in code instead of a manifest
        self.recipe_fields, self.builder = tuple(recipe_fields), builder
        self.root_env, self.python_env = root_env, python_env
        self.info_file = self.kind + '.json'

    def is_uri(self, uri):
        return isinstance(uri, str) and uri.startswith(self.scheme)

    def parse_uri(self, uri):
        """'<scheme>://<name>' -> '<name>' (an entry of the manifest)."""
        if not self.is_uri(uri):
            raise ValueError('not a %s uri: %r' % (self.kind, uri))
        name = uri[len(self.scheme):].strip('/')
        if not _NAME_RE.match(name):
            raise ValueError('bad %s model name in %r (lower case, digits, _)' % (self.label, uri))
        return name

    def entries(self, path=None):
        """{name: entry} of the manifest (or the table)."""
        if self.table is not None:
            return dict(self.table)
        import yaml
        try:
            return yaml.safe_load(Path(path or self.manifest).read_text()) or {}
        except FileNotFoundError:
            return {}

    def entry(self, name, path=None):
        found = self.entries(path).get(name)
        if found is None:
            raise KeyError('no %s model %r (known: %s)' % (self.label, name, ', '.join(sorted(self.entries(path)))))
        return found

    def recipe(self, e):
        """The fields of an entry that decide the built files, and the builder version."""
        return dict({k: e[k] for k in self.recipe_fields if e.get(k) is not None}, builder=self.builder)

    def cache_root(self, asset_root=None):
        """$<root_env>, else <asset root>/<kind> (asset root: $SOBITS_SIM_ASSET_ROOT or export/)."""
        env = os.environ.get(self.root_env, '')
        if env:
            return Path(os.path.expanduser(env)).resolve()
        if asset_root is None:
            from sobits_sim_worlds.sim_control.profiles import default_asset_root
            asset_root = default_asset_root()
        return Path(asset_root) / self.kind

    def model_dir(self, name, root=None):
        return Path(root or self.cache_root()) / name

    def sim_file(self, sim, name, root=None):
        """The file simulator `sim` loads for a model."""
        d = self.model_dir(name, root)
        return {'isaac': d / (name + '.usda'), 'mujoco': d / (name + '.xml'), 'gz': d / 'model.sdf'}[sim]

    def info(self, name, root=None):
        """The status json of a built model, or None."""
        try:
            return json.loads((self.model_dir(name, root) / self.info_file).read_text())
        except (OSError, ValueError):
            return None

    def python(self):
        """Interpreter of the builder: $<python_env>, ~/venvs/simready/bin/python, else this one."""
        env = os.environ.get(self.python_env, '')
        if env:
            return os.path.expanduser(env)
        venv = Path.home() / 'venvs' / 'simready' / 'bin' / 'python'
        return str(venv) if venv.exists() else sys.executable

    def status(self, name, sim, want, root=None):
        """'ok', 'failed: <reason>' or None (not built, or built from another recipe than want)."""
        data = self.info(name, root)
        if not data or data.get('recipe') != want:
            return None
        return data.get('status', {}).get(sim)

    def ensure(self, uri, sim, asset_root=None, run=subprocess.run, manifest=None):
        """Path of the file `sim` loads for a uri; builds the model first when needed.

        Raises KeyError for a name the manifest does not list, RuntimeError when the build fails or the model does not
        work in that simulator."""
        if sim not in SIMS:
            raise ValueError('unknown simulator %r' % sim)
        manifest = manifest or self.manifest
        name = self.parse_uri(uri)
        want = self.recipe(self.entry(name, manifest))
        root = self.cache_root(asset_root)
        path = self.sim_file(sim, name, root)
        state = self.status(name, sim, want, root)
        if state is None or not path.exists():
            cmd = [self.python(), '-I', str(self.script), name, '--root', str(root)]
            cmd += ['--manifest', str(manifest)] if manifest else []
            proc = run(cmd, capture_output=True, text=True)
            if proc.returncode != 0:
                raise RuntimeError('%s %s failed (%s):\n%s' % (self.script.name, name, ' '.join(cmd),
                                                               proc.stderr[-2000:]))
            state = self.status(name, sim, want, root)
        if state != 'ok':
            raise RuntimeError('%s model %s is not available in %s: %s' % (self.label, name, sim, state))
        return path
