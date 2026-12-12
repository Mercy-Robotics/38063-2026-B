package org.firstinspires.ftc.teamcode.queenbee.logic.telemetry;

/**
 * Sends a {@link RobotSnapshot} to a {@link TelemetrySink} with the names and roles in {@link Topics}: pose, subsystem states,
 * ball counts (heldCount per element, launchCount, gamePiece), sensors, and mechanism readouts. Status only when it changes;
 * marks on shots and new balls. Pure Java (no Kinetic import), so it is unit-tested with a recording sink.
 * <p>
 * It does not call {@code sink.loop()}: the OpModes call it as the first line of {@code init_loop()} and {@code loop()}
 * (research/05-kinetic-contract.md), so Kinetic's loop-time topics measure the whole pass.
 */
public final class SnapshotPublisher {
    private final TelemetrySink sink;
    private String lastStatus = null;
    private int lastShots = -1;
    private int lastHeld = -1;

    public SnapshotPublisher(TelemetrySink sink) {
        this.sink = sink;
    }

    public void publish(RobotSnapshot s) {
        if (!sink.active()) {
            return;
        }
        String status = s.statusLevel + "|" + s.statusText;
        if (!status.equals(lastStatus)) {
            sink.status(s.statusLevel, s.statusText);
            lastStatus = status;
        }
        sink.pose(Topics.ODOMETRY, s.xIn, s.yIn, s.headingRad, s.vxIn, s.vyIn, s.omega, s.tags);

        sink.putRole(Topics.HAS_PIECE, Topics.ROLE_GAME_PIECE, s.hasPiece);
        sink.putRole(Topics.HELD_POLLEN, Topics.ROLE_HELD_COUNT, Topics.META_ELEMENT, "pollen", s.pollen);
        sink.putRole(Topics.HELD_NECTAR, Topics.ROLE_HELD_COUNT, Topics.META_ELEMENT, "nectar", s.nectar);
        sink.putRole(Topics.SHOTS, Topics.ROLE_LAUNCH_COUNT, null, null, s.shots);
        sink.put(Topics.HELD_UNKNOWN, s.unknown);
        sink.put(Topics.HELD, s.held);
        sink.put(Topics.LIMIT_COUNT, s.limitCount);
        sink.put(Topics.UNCONFIRMED, s.unconfirmed);
        sink.put(Topics.MIX, s.mix);
        sink.put(Topics.SUSPECT, s.suspect);

        sink.put(Topics.MODE, s.mode);
        sink.put(Topics.INTAKE_STATE, s.intakeState);
        sink.put(Topics.VISOR, s.visor);
        sink.put(Topics.INDEXER_STATE, s.indexerState);
        sink.put(Topics.FLOWER_STATE, s.flowerState);
        sink.put(Topics.FLOWER_REASON, s.flowerReason);
        sink.put(Topics.FLOWER_PULLS, s.flowerPulls);
        sink.put(Topics.FIRE_BLOCK, s.fireBlock);
        sink.put(Topics.RANGE_IN, s.rangeIn);
        sink.put(Topics.TURRET_HOMED, s.turretHomed);
        sink.put(Topics.TURRET_HOME_STATE, s.turretHomeState);
        sink.put(Topics.LIFT_HOME_STATE, s.liftHomeState);
        sink.put(Topics.AUTO_STEP, s.autoStep);

        sink.put(Topics.S1_MM, s.s1Mm);
        sink.put(Topics.S1_HUE, s.s1Hue);
        sink.put(Topics.S2_STAGED, s.s2Staged);
        sink.put(Topics.S3_MM, s.s3Mm);
        sink.put(Topics.WALL_FRONT_MM, s.wallFrontMm);
        sink.put(Topics.WALL_LEFT_MM, s.wallLeftMm);
        sink.put(Topics.WALL_RIGHT_MM, s.wallRightMm);
        sink.put(Topics.WALL_REAR_MM, s.wallRearMm);
        sink.put(Topics.VISION_FIX_AGE, s.fixAgeSec);
        sink.put(Topics.VISION_AIM_TRIM, s.aimTrimDeg);
        sink.put(Topics.VISION_REJECT, s.visionReject);
        sink.put(Topics.DRIFT_WALL, s.driftWall);
        sink.put(Topics.DRIFT_TAGS, s.driftTags);
        sink.put(Topics.DRIFT_CONTACT, s.driftContact);

        sink.mechanism(Topics.MECH_SHOOTER, s.shooterTargetRpm, s.shooterRpm, s.shooterAtSpeed);
        sink.mechanism(Topics.MECH_TURRET, s.turretTargetDeg, s.turretDeg, s.turretOnTarget);
        sink.mechanism(Topics.MECH_HOOD, s.hoodTargetDeg, s.hoodDeg, Math.abs(s.hoodTargetDeg - s.hoodDeg) <= 1.0);
        sink.mechanism(Topics.MECH_LIFT, s.liftTargetMm, s.liftMm, s.liftAtTarget);
        sink.mechanism(Topics.MECH_FLOWER_SWING, s.swingTargetDeg, s.swingDeg, Math.abs(s.swingTargetDeg - s.swingDeg) <= 0.5);

        if (lastShots >= 0 && s.shots > lastShots) {
            sink.mark("Shot " + s.shots);
        }
        if (lastHeld >= 0 && s.held > lastHeld) {
            sink.mark("Piece in");
        }
        lastShots = s.shots;
        lastHeld = s.held;
    }
}
