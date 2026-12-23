# shared

Plain Java compiled into the robot app, FieldLab, and the laptop analyzer.

| Folder | Package | Holds |
|---|---|---|
| `fieldmath/` | `org.firstinspires.ftc.shared.fieldmath` | Statistics, the `data/fieldlab.json` model, the FieldLab card file format |
| `bench/` | `org.firstinspires.ftc.shared.bench` | CPU kernels and synthetic loop mixes (team main code never imports these) |

Only `java.*` and `org.firstinspires.ftc.shared.*` imports are allowed (`bench/PathfinderKernel` also uses
`com.kinetic.auto`). `arch/SharedPurityTest` enforces this.
