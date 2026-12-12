package org.firstinspires.ftc.teamcode.queenbee.logic.telemetry;

/** Everything the dashboard shows for one loop, filled by the robot. Plain data. */
public final class RobotSnapshot {
    public double xIn, yIn, headingRad, vxIn, vyIn, omega;
    public int tags;
    public String mode = "";
    /** {@code pollen + nectar == held}: UNKNOWN balls are in {@code pollen} (and also in {@code unknown}). */
    public int held, unconfirmed, limitCount, pollen, nectar, unknown;
    public String mix = "";
    public boolean suspect;
    public boolean hasPiece;
    public int shots;
    public String intakeState = "", visor = "", indexerState = "", flowerState = "", flowerReason = "", fireBlock = "";
    public int flowerPulls;
    public double rangeIn = Double.NaN;
    public double s1Mm = Double.NaN, s1Hue = Double.NaN, s3Mm = Double.NaN;
    /** Wall distance sensors (mm, NaN if no reading this loop). */
    public double wallFrontMm = Double.NaN, wallLeftMm = Double.NaN, wallRightMm = Double.NaN, wallRearMm = Double.NaN;
    /** Limelight: seconds since the last fix (NaN if none), the aim trim (deg), and why the last frame gave no fix. */
    public double fixAgeSec = Double.NaN, aimTrimDeg;
    public String visionReject = "";
    /** Drift lines (reference minus odometry) per source: wall sensors, tag pose, contact re-anchors. */
    public String driftWall = "", driftTags = "", driftContact = "";
    public boolean s2Staged;
    public double shooterTargetRpm, shooterRpm;
    public boolean shooterAtSpeed;
    public double turretTargetDeg, turretDeg;
    public boolean turretOnTarget, turretHomed;
    /** Topics.HOME_IDLE, HOME_HOMING, HOME_DONE, or HOME_FAULT. */
    public String turretHomeState = Topics.HOME_IDLE, liftHomeState = Topics.HOME_IDLE;
    public double hoodTargetDeg, hoodDeg;
    public double liftTargetMm, liftMm;
    public boolean liftAtTarget;
    public double swingTargetDeg, swingDeg;
    public int autoStep = -1;
    public String statusLevel = "ok";
    public String statusText = "";
}
