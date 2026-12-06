# models/

The Gazebo models of sobits_sim_worlds (`<model>/model.sdf`, `model.config`, meshes, textures) are not
kept in git: they are on Hugging Face, public models in
[team-sobits/sobits_sim_assets](https://huggingface.co/datasets/team-sobits/sobits_sim_assets) and private
ones in `team-sobits/sobits_sim_assets_private`, as [config/model_assets.yaml](../config/model_assets.yaml)
says. Fetch them before `colcon build`:

```bash
python3 scripts/download_models.py   # private models need team-sobits access (hf auth login)
```

To add or change a model: edit it here, add or update its entry in `config/model_assets.yaml`, run
`python3 scripts/check_model_assets.py --publishable`, then `python3 scripts/publish_models.py --dry-run`
and `python3 scripts/publish_models.py`. Commit the manifest change to git with the world changes that use it.
