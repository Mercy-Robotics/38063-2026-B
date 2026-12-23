# AdvantageScope robot template

`robot-template/config.json` is the shape of AdvantageScope's custom robot folder. Offsets are zero and there are no
model files. The real folder stays on your computer until `data/decisions.json` shows `cad_approved` and
`design_frozen`; the public-repo guard refuses mesh files.

```
<robot folder>/
  config.json   this file with the real name and offsets
  model.glb     drive base
  model_0.glb   turret
  model_1.glb   hood
  model_2.glb   lift
  model_3.glb   shovel
  model_4.glb   intake
```

Export every model in the robot frame: floor, footprint center, +x forward (intake), +y left, +z up, meters.

To use it: Help, Show Assets Folder; put the folder under `Robot_<Name>`; in the 3D field tab pick the robot, add
`AScope/Field/Truth` (sim) or `AScope/Field/Robot` (robot log) as the pose, and `AScope/Field/Robot/Components` as the
component poses.
