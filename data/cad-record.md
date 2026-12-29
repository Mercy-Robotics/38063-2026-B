# CAD design record

Values read from the CAD that are not numbers in a stable CAD snapshot. `data/carried.json` cites these lines, and the
extractor checks that each witness still matches. Change a line only when the CAD changes.

| `size.turretSweepLimit` | 131.3 | mm | carried: LR section 7, witness `131\.3` | LAYOUT |
| `size.ruleStartCube`, `ruleMaxLength`, `ruleMaxWidth`, `ruleMaxHeight` | 457.2, 609.6, 457.2, 736.6 | mm | carried: `research/01-biobuzz-rules.md` R102, R105 (18 x 24 x 29 in in play; unchanged in TU13, `MANUAL-TU13.md` 3) | FINAL |

| `mass.liftCarried` | 4,267 | g | final CAD 2026-12-20 mass table: shooter 1,964 + turret 1,366 + the moving share of lift 786, wiring 85, and cable wrap 66 (from each CG rise over 150 mm) | LAYOUT [est] |
| `mass.yawInertia` | 0.75 | kg m^2 | cad_call (`code_export.json` `inertia.izz`); fallback carried [est] upper bound (uniform 452 mm square) | [est] |

| `drive.wheelDiameter`, `wheelWidth` | 104.0, 40.0 | mm | ast: `drive_corner_fl.py` `DEFAULTS["wheel_d"]`, `["wheel_w"]` | FINAL (part); rolling diameter [MEASURE] |
| `drive.frontAxle` | 65.0, 188.0, 52.0 | mm | ast: `drive_corner_fl.py` `DEFAULTS["axle"]` | LAYOUT |
| `drive.rearAxleXz` | -160.0, 52.0 | mm | carried: `drive_parts.py`, witness `-160` near `rear_axle` | LAYOUT |

| `drive.beltTeethFront`, `beltTeethRear`, `motorToWheel` | 72, 55, 1.0 (24T:24T) | count | ast: `DEFAULTS["belt_teeth"]`; ast `drive_parts.py` `REAR_BELT_TEETH`; carried 24T:24T | LAYOUT |
| `drive.motorRpm`, `drive.motorPart` | 312, "5203-2402-0019" | rpm | carried: CJ actuators "Drive FL", witness `312 rpm` | FINAL (confirm after weighing) |

| `drive.tipThreshold.*` (6) | stowed 0.502 fwd, 0.753 rear, 1.036 side; deployed 0.414, 0.664, 0.897 | g | final CAD 2026-12-20 CG over the wheel contacts: (65 - x)/z, (x + 160)/z, (188 - abs(y))/z | LAYOUT [est] |

| `odometry.pinpointCenter` | -167.0, -80.0, 15.0 | mm | ast: `electronics.py` `PINPOINT_C` | LAYOUT |
| `odometry.podKind` | "goBILDA 4-bar pod" | text | carried: `drive.py` comment at `POD_FWD_C` | FINAL; SDK preset `GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD` (SDK 12.0 Hardware library) |
| `imu.hubFlip` | true | bool | ast: `electronics.py` `HUB_FLIP["L"]` | LAYOUT |
| `imu.logoFacing`, `imu.usbFacing` | RIGHT, UP | enum | derived from `electronics.py` `CH`, `HUB_FLIP` (outboard face at y +140, turned 180 deg) | LAYOUT [VERIFY on the hub] |

| `turret.axis` | -100.0, 0.0 | mm | ast: `turret.py` `AX` | LAYOUT |
| `turret.housingZ` | 255.0 | mm | ast: `turret.py` `Z_HOUSING` | LAYOUT |
| `turret.ringPitchRadius`, `pinionPitchRadius`, `meshRadius` | 70.4, 25.6, 96.0 | mm | ast: `RING_PITCH_R`, `PINION_PITCH_R`, `MESH_R` | FINAL |

| `turret.pinionAngles` | A 135, B 225 | deg | ast: `PINION_DEG` | FINAL |
| `turret.encoderGearAngle` | 0.0 | deg | ast: `ENC_DEG` | FINAL |

| `turret.softLimit` | 190.0 | deg | ast: `SOFT_DEG` | FINAL |

| `turret.idleTrackLimit` | 185.0 | deg | carried: SS section 7, witness `185` | FINAL (limit) |
| `turret.encoderCountsPerRev` | 8192 | count | carried: SS section 7 (written for the V1) | [VERIFY for the V2 REV-11-3174] |

| `turret.servoTopSpeed` | 300 | deg/s | carried: SS section 7 | [est] |
| `turret.wrapSpareMin` | 26 | deg | carried: LR section 12 | LAYOUT |

| `shooter.motorPart`, `motorCountsPerRev` | "5203-2402-0001", 28 | count | carried: CJ actuators "Flywheel", SS section 2 | FINAL |
| `shooter.motorPulleyTeeth`, `mainPulleyTeeth` | 16, 24 | count | carried: `shooter.py`, witnesses `3417-4008-0016` and `3417-4008-0024` | LAYOUT (SS's 1:1 is STALE) |

| `shooter.mainShaft` | -172.0, 399.0 | mm (x, z) | ast: `shooter_parts.py` `SHAFT` | LAYOUT |

| `shooter.flywheelDiameter`, `flywheelY` | 82, -49.0 | mm | carried witness `3628-0032-0082`; ast `FLY_Y` | LAYOUT |
| `shooter.rollerRest` | -52.8, 420.0 | mm (x, z) | ast: `shooter.py` `ROLLER_XZ` | LAYOUT |
| `shooter.rollerDiameter` | 48 | mm | carried: witness `3613-4008-0048` | LAYOUT |
| `shooter.gearG1Teeth`, `gearG2Teeth` | 36, 40 | count | carried: `shooter.py` witness `36 \* 0\.8, 40 \* 0\.8` | LAYOUT |
| `shooter.rollerPerMain`, `surfaceRatio` | 1.21765, 0.8118 (G1 36T to G2 40T, J2 23T, pulley R 17T, belt 46T) | ratio | final CAD 2026-12-20 `shooter.py` `PULLEY_J2_TEETH`, `PULLEY_R_TEETH`: 0.9 x 23/17; check: `surfaceRatio = rollerPerMain x 48 / 72` | LAYOUT |
| `shooter.inertiaMain` | 3.23e-4 | kg m^2 | S3 study 3.216e-4 at a 1.20 roller ratio and the 16:24 belt; the roller share (0.32e-4) scaled to 1.21765 | [est] |

| `shooter.floatMax`, `floatDegAtMax` | 27.0, 24.07 | mm, deg | ast: `shooter_parts.py` `FLOAT_DEG_27`; carried 27 (`float_matrix` range) | LAYOUT |
| `shooter.floatPollen`, `floatNectar` | 0.0, 20.4 | mm | carried: SS sections 3.1 and 5 | [VERIFY: bench squeeze test] |
| `shooter.hoodK`, `hoodJ`, `hoodPhiStow` | (30.4, 0), (150.4, 0), -14.66 | mm, deg | ast: `shooter_parts.py` `HOOD_K`, `HOOD_J`, `PHI_STOW` | LAYOUT |

| `hood.softHigh`, `hood.softLow` | 79.0, 46.0 | deg | carried: CJ actuators "Hood", witness `46` | FINAL |
| `hood.sectorPitchRadius`, `pinionPitchDiameter`, `ratio` | 78.0, 39.0, 4.0 | mm, ratio | ast: `shooter.py` `SECTOR_R[1]`, `PINION_PD`; derived ratio | LAYOUT |

| `shot.releaseConceptZ` | 425 to 446 | mm | carried: CH section 1 (WARN-level cross-check only) | LAYOUT |

| `limelight.lens` | -99.9, 95.0, 424.95 (robot, turret 0, lift 0) | mm | cad_call: `shooter.ll_extrinsics()["lens_lift0"]`; fallback carried LR section 15, witness `95\.0 mm` | LAYOUT |
| `limelight.bodyCenter` | -93.12, 100.0, 420.0 | mm | ast: `shooter.py` `LLP_CENTER` | LAYOUT |
| `limelight.lensLocal` | -0.02, 5.0, 8.4 | mm | ast: `shooter.py` `LL_LENS_LOCAL` (vendor STEP) | FINAL (vendor) |

| `limelight.yawAtTurret0`, `roll` | 180.0, 90.0 | deg | cad_call `ll_extrinsics()` `yaw_deg`, `roll_deg`; fallback carried | FINAL; image rotation [VERIFY] |

| `webcam.center`, `yaw`, `pitch` | (207.07, 0, 334.0), 0, -25 | mm, deg | final CAD 2026-12-20 webcam mount (user decision P1, 2026-12-18: 25 deg down) | LAYOUT; lens [VERIFY] |

| `lift.deckZ` | 249.0, 255.0 | mm | ast: `Z_DECK` | LAYOUT |
| `lift.motorAxis`, `motorPart` | (50.0, 230.0), "5203-2402-0014" | mm | ast: `MOTOR_C`; carried CJ actuators "Lift" | LAYOUT |
| `lift.mmPerPulleyTurn` | 80 | mm | carried: CH section 2.4 (16T HTD5) | LAYOUT |
| `lift.motorCountsPerRev` | 384.5 | count | carried: SS section 8 | [VERIFY goBILDA] |

| `lift.softLow`, `lift.softHigh` | 2.0, 148.0 (CJ) vs 0.0, 146.0 (CH 2.4) | mm | carried, both | **CONFLICT** (interim 2 and 148; section 12) |
| `lift.freeSpeed` | 580 | mm/s | carried: CH 2.4 | [est] |

| `indexer.motorPart`, `motorRpm` | "5203-2402-0003", 1,620 | rpm | carried: CJ actuators "Indexer" | LAYOUT |
| `indexer.laneShaft`, `columnShaft` | (42, 113), (-66, 60) | mm | ast: `indexer.py` `LANE_SHAFT`, `COL_SHAFT` | LAYOUT |
| `indexer.kickerZ`, `columnTopZ` | 221.59, 247.0 | mm | final CAD 2026-12-20 `indexer.py` `KICK_Z`, `TOP` | LAYOUT |
| `indexer.gateSpline` | -2.0, -55.5, 204.5 | mm | ast: `GATE_SPLINE` | LAYOUT |
| `indexer.gateCrankRadius`, `gateStroke` | 34, 68 | mm | carried: `indexer.py` docstring, witness `34 mm crank` | LAYOUT |
| `indexer.gateFingerZ` | 202.0, 208.0 | mm | ast: `FINGER_Z` | LAYOUT |
| `indexer.ballSpeed` | 4.07 | m/s | carried: CH 2.3 | FINAL as designed |

| `indexer.s2Beam` | -134, +/-57.6, 149 | mm | final CAD 2026-12-20 `indexer.py` `S2_HALF` (housing faces and LED center) | LAYOUT |
| `indexer.cadencePollen`, `cadenceNectar` | 0.35, 0.5 | s | carried: CH 2.6 | [est] |

| `intake.motorPart`, `motorRpm` | "5203-2402-0005", 1,150 | rpm | carried: CJ actuators "Intake" | FINAL |
| `intake.jackshaftToRollerTeeth` | 19, 38 (belt 55T) | count | final CAD 2026-12-20 `intake.py` | LAYOUT |

| `intake.s3Center`, `s3LensX` | (111.5, 154.0, 40.0), 116 | mm | ast: `S3_C`; derived lens face | LAYOUT |
| `intake.vectorWheelZ` | 38.0, 56.0 | mm | ast: `VEC_Z` | LAYOUT |

| `shovel.insertUndersideZ`, `tipX` | 11.913, 278.97 | mm | final CAD 2026-12-20 `flower_shovel.py` (bed underside and tip at INSERT) | LAYOUT |
| `shovel.tiltNominal` | 9.0 | deg | shovel v2 spec 16: DRAIN default | LAYOUT [VERIFY on a real FLOWER] |
| `shovel.tiltMin`, `shovel.tiltMax` | 8.5, 13.0 | deg | shovel v2 spec 16: DRAIN low and the staged ceiling (the set cap is 9.9) | LAYOUT [VERIFY on a real FLOWER] |
| `shovel.dockSlowSpeed`, `dockSlowDistance` | 0.2, 80 | m/s, mm | the drive code's approach (`DockController`) | [VERIFY on the robot] |
| `shovel.dockLateralTol`, `dockYawTol` | 50, 2 | mm, deg | shovel v2 spec 16: docking gate F8 | LAYOUT |
| `shovel.secondsPerFlower` | 3.1 | s | estimate from the v1 shovel; time it on the robot | [est] |

| `wall.<front,left,right,rear>.lens` | (210, 0, 253.3), (0, 205, 256), (0, -205, 256), (-210, 0, 153.5) | mm | final CAD 2026-12-20 `chassis.py` `WALL_LENS` | LAYOUT |

| `wall.coneFull` | 25 | deg | carried: SR | FINAL (part) |
| `wall.cleanRange` | 253 (front, left, right), 280 (rear) | mm | carried: SR, LR section 15 | LAYOUT |
| `wall.window` | 15 (front, rear), 20 (sides) | mm | carried: user decision (rear 15), notes | LAYOUT |
| `wall.analogFullScaleMm`, `analogFullScaleV` | 1000, 3.3 | mm, V | carried: SR table (goBILDA 3124 analog) | [VERIFY on the bench] |

| `lights.ledXy` | -34.0, 182.0 | mm | ast: `electronics.py` `LED_XY` | LAYOUT |
| `lights.colorPositions` | off 0.0 ... white 1.0 (11 values) | servo position | carried: the StarterBot's goBILDA color table (read only) | FINAL (vendor) [VERIFY on the Queen Bee unit: beta test KB-14] |

`carried.json` `clearance_interim`: shovel not STOW requires lift at or under 2 mm (the v1 visor rules went with the visor, retired with shovel

| I6 | Start box at or under 457.2 mm minus 2.0 mm (rule 22) on every axis | ERROR |
