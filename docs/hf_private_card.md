---
license: other
license_name: team-sobits-internal
pretty_name: SOBITS Simulation Assets (private models)
tags:
  - robotics
  - simulation
  - gazebo
  - robocup-at-home
---

# SOBITS Simulation Assets: private models

The Gazebo models of [sobits_sim_worlds](https://github.com/TeamSOBITS/sobits_sim_worlds) that are
not public: 3D scans of people and models whose licence is unclear.
`config/model_assets.yaml` in the GitHub repository decides which models live here; the public ones,
the worlds' USD/MJCF exports and the dataset documentation are in
[team-sobits/sobits_sim_assets](https://huggingface.co/datasets/team-sobits/sobits_sim_assets).

**For team-sobits members only. Do not redistribute these files or make this repository public.**

## Layout

```
models/<model>/          Gazebo model: model.sdf, model.config, meshes, textures
models_attribution.md    origin, author and licence of each model (generated from the manifest)
```

## Download

Into a sobits_sim_worlds checkout, together with the public models (needs `hf auth login` or
`HF_TOKEN` of an account in the team-sobits organization):

```bash
python3 scripts/download_models.py                       # public + private
python3 scripts/download_models.py --models owada_sitting
```

Without access the script skips these models with a warning.

## Updating

Do not edit this repository by hand: `scripts/publish_models.py` in sobits_sim_worlds uploads
`models/`, this card and `models_attribution.md` from a checkout.
