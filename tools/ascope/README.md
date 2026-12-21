# AdvantageScope robot template

`robot-template/config.json` is the shape of the custom robot folder AdvantageScope loads for the 3D field view
(AUTONOMY.md 14, `docs/design/SIM-ARENA.md` 6). It is a template only: every offset is zero and the folder has no model
files. The real folder (the meshes and the offsets measured from the robot CAD) is made by a local tool outside this
repository and stays local until `data/decisions.json` shows both `cad_approved` and `design_frozen` (decision R1);
`tools/guards/check_public.py` refuses mesh files anywhere in the repo.

## Folder layout

```
<robot folder>/
  config.json      this file, with the real name and offsets
  model.glb        the drive base (everything that never moves relative to the chassis)
  model_0.glb      turret
  model_1.glb      hood
  model_2.glb      lift
  model_3.glb      shovel
  model_4.glb      intake (no moving joint since the visor retired)
```

The component order is the order of `AScope/Field/Robot/Components` (`AScopeContract.componentName`): turret, hood,
lift, shovel, intake. Each component's poses are robot-relative and already contain its pivot (`AScopeView.Rig`), so
each component model keeps the robot origin (zeroed position 0) and is exported in the same frame as `model.glb`:
floor, footprint center, +x forward (intake side), +y left, +z up, meters.

## Fields

| Field | Template value | Real value (local only) |
|---|---|---|
| `name` | `Robot (template)` | the robot's display name |
| `isFTC` | `true` | `true` (FTC field and frame) |
| `rotations` | none | the turns that take the CAD's axes to the robot frame |
| `position` | zero | the shift that puts the footprint center on the floor at the origin |
| `cameras` | none | optional camera views (name, rotations, position, resolution, fov) |
| `components[i].zeroedRotations` | none | none when the component meshes share the robot frame |
| `components[i].zeroedPosition` | zero | zero when the component meshes share the robot frame |

## Using it

In AdvantageScope: Help, then Show Assets Folder; put the local robot folder under `Robot_<Name>`; in the 3D field
tab pick the robot, add `AScope/Field/Truth` (or `AScope/Field/Robot` on a robot log) as the robot pose, and add
`AScope/Field/Robot/Components` as its component poses. The other autonomy entries (`AScope/Field/Partner`,
`Opponents`, `Tracks/Robots`, `Tracks/Balls/*`, `Path/Active`) add as robots, game pieces, and a trajectory.
