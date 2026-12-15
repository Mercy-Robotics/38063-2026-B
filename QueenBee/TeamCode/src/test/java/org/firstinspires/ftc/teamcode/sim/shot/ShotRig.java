package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.shot.ShotInputs;

/**
 * The shot rig (M4-PLAN.md 6, G17): scripted robot kinematics, sensor noise, and the truth launch, flight, and contact
 * of {@link TruthLaunch}, {@link TruthFlight}, and {@link CellContact}, around one {@link ShotPolicy}. It runs the shot
 * sim gates of TEST-PLAN.md 6.10 now, before M5's {@code FireMachine} brings shots into the match sim.
 * <p>
 * One shot ({@link #shoot}): the robot is put at a spot (range and bearing from the aim point, a heading, and for a
 * moving shot a constant field velocity and yaw rate); a new ball is drawn from the world; the wheel starts at its idle
 * speed, the turret at 0, the hood at mid. Each 20 ms loop the rig moves the truth robot and the mechanism plants,
 * fills {@link ShotInputs} from the truth plus sensor noise, and asks the policy. When the policy fires, the ball leaves
 * after the command-to-release time plus jitter, from the truth state then; the truth flight runs with contacts until
 * the ball settles in the cup or lands away from it. A policy that never fires within {@link #MAX_WAIT_S} is a
 * refusal (recorded with its last reason), never a guess.
 * <p>
 * Plants [est]: the turret servoes its encoder reading to the command (first order 0.04 s, 300 deg/s) plus the
 * feedforward rate; the hood servoes its feedback (0.05 s, 200 deg/s); the wheel (0.08 s, at most 250 rad/s^2 of
 * spin-up). Sensor noise [est, matching the SHOT-PHYSICS.md 11.2 defaults]: pose 25 mm and heading 0.5 deg per shot
 * (as if just after a fix), velocity 0.02 m/s + 3%, the wheel observer 0.5% per shot plus 0.3% per loop. The shot's own
 * scatter (exit speed, angle, yaw, spin, release, gate jitter) is the world's ({@link ShotTruthWorld}).
 * <p>
 * The rig is not the field: it places the robot by range and bearing from the CELL and ignores the walls (the grid's
 * 3.5 m spots do not fit in front of a CELL on the real field; docs/m4/handoffs-m4-sim.md).
 */
public final class ShotRig {
    public static final double LOOP_S = 0.020;
    public static final double MAX_WAIT_S = 3.0;
    /** Sub-step for the truth robot and plants between loops and during the release delay. */
    private static final double PLANT_DT_S = 0.002;

    // ---- plants [est]
    public static final double TURRET_TAU_S = 0.04;
    public static final double TURRET_RATE_MAX = StrictMath.toRadians(300.0);
    public static final double HOOD_TAU_S = 0.05;
    public static final double HOOD_RATE_MAX = StrictMath.toRadians(200.0);
    public static final double WHEEL_TAU_S = 0.08;
    public static final double WHEEL_ACCEL_MAX = 250.0;
    public static final double WHEEL_IDLE_RAD_PER_S = 1500.0 * 2.0 * StrictMath.PI / 60.0;
    // ---- sensor noise [est, SHOT-PHYSICS.md 11.2]
    public double sigmaPosM = 0.025;
    public double sigmaHeadingRad = StrictMath.toRadians(0.5);
    public double sigmaVelMps = 0.02;
    public double sigmaVelRel = 0.03;
    public double sigmaWheelBiasRel = 0.005;
    public double sigmaWheelLoopRel = 0.003;
    /** Read-to-write time the rig reports and uses (s). */
    public double readToWriteS = 0.015;
    public double fixAgeS = 0.2;

    /** The world (truth). */
    public final ShotTruthWorld world;
    /** The target CELL and its scene. */
    public final CellContact.Cell cell;
    public final CellContact scene = new CellContact();
    public final TruthLaunch launch;
    public final TruthFlight flight = new TruthFlight();
    public final Known known = new Known();
    private final ShotTruthWorld.Rng rigRng;

    // ---- truth state (the oracle may read these; nothing else should)
    public double tS;
    public double xM;
    public double yM;
    public double thetaRad;
    public double vxMps;
    public double vyMps;
    public double omegaRadPerS;
    /** Turret and hood as their sensors read them; the truth angles add the per-shot biases. */
    public double turretSensorRad;
    public double turretRateRadPerS;
    public double turretBiasRad;
    public double hoodSensorRad;
    public double hoodRateRadPerS;
    public double hoodBiasRad;
    public double wheelRadPerS;
    public double liftM;
    public final ShotTruthWorld.Ball ball = new ShotTruthWorld.Ball();
    private double poseBiasX;
    private double poseBiasY;
    private double poseBiasT;
    private double wheelBias;

    private final ShotInputs in = new ShotInputs();
    private final ShotPolicy.Decision dec = new ShotPolicy.Decision();
    private final TruthLaunch.Mech mech = new TruthLaunch.Mech();
    private final CellContact.Result result = new CellContact.Result();

    public ShotRig(ShotTruthWorld world) {
        this.world = world;
        this.cell = fieldCell(HiveModel.FIT_AUD_UP);
        cell.addTo(scene, world.corCell, world.muCell);
        scene.add(new CellContact.Ground(0.0, ShotTruthWorld.COR_TILE, ShotTruthWorld.MU_TILE));
        this.launch = RobotModel.truthLaunch();
        this.rigRng = new ShotTruthWorld.Rng(world.seed * 31L + 7L);
        known.alliance = 0;
        known.hiveTiltCode = HiveModel.FIT_AUD_UP;
    }

    /**
     * The red HIVE's up CELL from {@code FieldConfig} (audience-side CELL up for {@code FIT_AUD_UP}). The opening plane
     * passes through the aim point ({@code hive.aimOut}, {@code hive.aimZ}) with the lip where that plane meets
     * {@code hive.cellLipZ}, the same anchor as the robot's {@code HiveModel.target} (M4 INTEGRATE: the SIM handoff's
     * "the CELL anchor must match", else every grid shot carries a fixed vertical bias of about 90 mm along the normal).
     * Both are [MEASURE] defaults until a real CELL is measured.
     */
    public static CellContact.Cell fieldCell(int tiltCode) {
        int outSign = tiltCode == HiveModel.FIT_AUD_UP ? -1 : 1;
        double pivotY = 0.5 * FieldConfig.FIELD_SIZE_M;
        double cx = FieldConfig.HIVE_RED_CENTER_X_M;
        double aimY = pivotY + outSign * FieldConfig.HIVE_AIM_OUT_M;
        double lipOut = FieldConfig.HIVE_AIM_OUT_M + (FieldConfig.HIVE_AIM_Z_M - FieldConfig.HIVE_CELL_LIP_Z_M)
                / StrictMath.tan(FieldConfig.HIVE_CELL_OPENING_TILT_RAD);
        return new CellContact.Cell(cx, pivotY, outSign, lipOut, FieldConfig.HIVE_CELL_LIP_Z_M,
                FieldConfig.HIVE_CELL_OPENING_TILT_RAD, FieldConfig.HIVE_CELL_OPENING_WIDTH_M,
                FieldConfig.HIVE_CELL_OPENING_SIDE_M, FieldConfig.HIVE_CELL_OPENING_PEAK_M,
                FieldConfig.HIVE_CELL_DEPTH_M, cx, aimY, FieldConfig.HIVE_AIM_Z_M);
    }

    /** What a policy other than the oracle may know. */
    public static final class Known {
        /** 0 red, 1 blue. */
        public int alliance;
        /** Our HIVE's tilt state ({@code HiveModel.FIT_*}). */
        public int hiveTiltCode;
        public BallType piece = BallType.POLLEN;
        public double tNowS;
        public int loop;
        /** Shots this policy has fired in this run (calibration counts). */
        public int shotsFired;
    }

    /** Where and how the robot is for one shot. */
    public static final class Spot {
        /** Horizontal range from the turret axis to the aim point, m. */
        public double rangeM;
        /** Bearing off the CELL's outward axis, rad (0 = straight out). */
        public double bearingRad;
        /** Turret angle the robot's heading leaves for the shot, rad (0 = shooting rearward). */
        public double turretNeedRad;
        public double vxMps;
        public double vyMps;
        public double omegaRadPerS;
        public int piece;
        public double liftM;

        public Spot set(double rangeM, double bearingRad, double turretNeedRad, int piece) {
            this.rangeM = rangeM;
            this.bearingRad = bearingRad;
            this.turretNeedRad = turretNeedRad;
            this.piece = piece;
            this.vxMps = 0;
            this.vyMps = 0;
            this.omegaRadPerS = 0;
            this.liftM = 0;
            return this;
        }

        public Spot moving(double vx, double vy, double omega) {
            this.vxMps = vx;
            this.vyMps = vy;
            this.omegaRadPerS = omega;
            return this;
        }
    }

    /** One shot's record. */
    public static final class ShotRecord {
        public int piece;
        public double rangeM;
        public double bearingRad;
        public double speedMps;
        public double omegaRadPerS;
        public boolean fired;
        public boolean made;
        public CellContact.Outcome outcome;
        public int loopsToFire;
        public double pMake;
        public int reasonCode;
        public String reasonName;
        public double latM;
        public double vertM;
        public boolean crossed;
        public double crossX;
        public double crossY;
        public double crossZ;
        public double predX;
        public double predY;
        public double predZ;
        public double exitMps;
        public double wheelAtReleaseRadPerS;
        public double gripShare;
        public int contacts;
        /** Descent angle and speed at the opening-plane crossing, and the first and last shapes touched. */
        public double descentRad;
        public double arriveMps;
        public String firstShape;
        public String lastShape;

        void clear() {
            fired = false;
            made = false;
            outcome = null;
            loopsToFire = -1;
            pMake = Double.NaN;
            reasonCode = -1;
            reasonName = "";
            latM = Double.NaN;
            vertM = Double.NaN;
            crossed = false;
            predX = Double.NaN;
            predY = Double.NaN;
            predZ = Double.NaN;
            contacts = 0;
        }
    }

    /** The CELL's aim point and outward horizontal normal angle (the rig's frame for spots). */
    public double aimX() {
        return cell.aimX;
    }

    public double aimY() {
        return cell.aimY;
    }

    public double aimZ() {
        return cell.aimZ;
    }

    /** Angle of the CELL's outward horizontal normal (the direction from the CELL toward a shooter in front). */
    public double outwardAngleRad() {
        return StrictMath.atan2(cell.ny, cell.nx);
    }

    /** Places the truth robot for a spot at time 0 (turret axis at the spot). */
    public void place(Spot spot) {
        double a = outwardAngleRad() + spot.bearingRad;
        double tx = aimX() + spot.rangeM * StrictMath.cos(a);
        double ty = aimY() + spot.rangeM * StrictMath.sin(a);
        double shotHeading = a + StrictMath.PI;                    // from the turret axis toward the aim point
        thetaRad = wrap(shotHeading - StrictMath.PI - spot.turretNeedRad);
        double ax = QbConfig.Turret.AXIS_X_M;
        xM = tx - ax * StrictMath.cos(thetaRad);
        yM = ty - ax * StrictMath.sin(thetaRad);
        vxMps = spot.vxMps;
        vyMps = spot.vyMps;
        omegaRadPerS = spot.omegaRadPerS;
        // a moving robot passes the spot halfway through the first second
        xM -= vxMps * 0.5;
        yM -= vyMps * 0.5;
        thetaRad = wrap(thetaRad - omegaRadPerS * 0.5);
        liftM = spot.liftM;
    }

    /**
     * Fires one shot from {@code spot} with {@code policy}. The record is reused (the caller copies what it keeps).
     */
    public ShotRecord shoot(ShotPolicy policy, Spot spot, ShotRecord rec) {
        rec.clear();
        rec.piece = spot.piece;
        rec.rangeM = spot.rangeM;
        rec.bearingRad = spot.bearingRad;
        rec.speedMps = Math.sqrt(spot.vxMps * spot.vxMps + spot.vyMps * spot.vyMps);
        rec.omegaRadPerS = spot.omegaRadPerS;
        tS = 0;
        place(spot);
        turretSensorRad = 0;
        turretRateRadPerS = 0;
        hoodSensorRad = 0.5 * (QbConfig.Hood.SOFT_LOW_RAD + QbConfig.Hood.SOFT_HIGH_RAD);
        hoodRateRadPerS = 0;
        wheelRadPerS = WHEEL_IDLE_RAD_PER_S;
        turretBiasRad = 0;
        hoodBiasRad = 0;
        poseBiasX = rigRng.gaussian(sigmaPosM);
        poseBiasY = rigRng.gaussian(sigmaPosM);
        poseBiasT = rigRng.gaussian(sigmaHeadingRad);
        wheelBias = rigRng.gaussian(sigmaWheelBiasRel);
        world.newBall(spot.piece, ball);
        known.piece = spot.piece == ShotTruthWorld.POLLEN ? BallType.POLLEN : BallType.OWN_NECTAR;
        known.loop = 0;
        known.tNowS = 0;
        policy.reset(known);
        dec.clear();
        dec.turretRad = turretSensorRad;
        dec.hoodRad = hoodSensorRad;
        dec.wheelRadPerS = WHEEL_IDLE_RAD_PER_S;
        int maxLoops = (int) Math.round(MAX_WAIT_S / LOOP_S);
        for (int k = 0; k < maxLoops; k++) {
            known.loop = k;
            known.tNowS = tS;
            fillInputs(spot);
            double tTarget = dec.turretRad;
            double rTarget = dec.turretRateRadPerS;
            double hTarget = dec.hoodRad;
            double wTarget = dec.wheelRadPerS;
            dec.clear();
            dec.turretRad = tTarget;
            dec.turretRateRadPerS = rTarget;
            dec.hoodRad = hTarget;
            dec.wheelRadPerS = wTarget;
            policy.decide(known, in, dec);
            rec.pMake = dec.pMake;
            rec.reasonCode = dec.reasonCode;
            rec.reasonName = dec.reasonName;
            if (dec.fire) {
                rec.fired = true;
                rec.loopsToFire = k;
                rec.predX = dec.predX;
                rec.predY = dec.predY;
                rec.predZ = dec.predZ;
                release(spot, rec);
                known.shotsFired++;
                world.shots++;
                policy.onResult(rec);
                return rec;
            }
            advance(LOOP_S);
        }
        rec.outcome = null;
        return rec;
    }

    /** The command-to-release delay the truth uses (before jitter): the robot's nominal value (5.6). */
    public double nominalTauS(int piece) {
        return readToWriteS + RobotModel.cmdToReleaseS(piece) + 0.5 * QbTuning.Shot.SERVO_FRAME_S;
    }

    private void release(Spot spot, ShotRecord rec) {
        double tau = nominalTauS(spot.piece) + world.shotGaussian(ShotTruthWorld.SIGMA_TAU_S);
        if (tau < 0.0) {
            tau = 0.0;
        }
        advance(tau);
        mech.piece = spot.piece;
        mech.xM = xM;
        mech.yM = yM;
        mech.thetaRad = thetaRad;
        mech.vxMps = vxMps;
        mech.vyMps = vyMps;
        mech.omegaRadPerS = omegaRadPerS;
        mech.turretRad = turretSensorRad + turretBiasRad;
        mech.turretRateRadPerS = turretRateRadPerS;
        mech.hoodRad = hoodSensorRad + hoodBiasRad;
        mech.liftM = liftM;
        mech.wheelRadPerS = wheelRadPerS;
        mech.feedMps = RobotModel.feedMps(liftM);
        launch.launch(world, ball, mech, flight);
        rec.exitMps = launch.exitMps;
        rec.wheelAtReleaseRadPerS = wheelRadPerS;
        rec.gripShare = launch.gripShare;
        wheelRadPerS = launch.omegaAfter;
        scene.flyCell(flight, cell, 4.0, result);
        rec.made = result.made;
        rec.outcome = result.outcome;
        rec.crossed = result.crossed;
        rec.crossX = result.crossX;
        rec.crossY = result.crossY;
        rec.crossZ = result.crossZ;
        rec.latM = result.latM;
        rec.vertM = result.vertM;
        rec.contacts = result.contacts;
        rec.lastShape = scene.lastShape;
        rec.firstShape = scene.firstShape;
        double vh = Math.sqrt(result.crossVx * result.crossVx + result.crossVy * result.crossVy);
        rec.descentRad = StrictMath.atan2(-result.crossVz, vh);
        rec.arriveMps = Math.sqrt(vh * vh + result.crossVz * result.crossVz);
    }

    /** Moves the truth robot and the plants forward by {@code dt}. */
    public void advance(double dt) {
        int n = Math.max(1, (int) Math.ceil(dt / PLANT_DT_S - 1e-9));
        double h = dt / n;
        for (int i = 0; i < n; i++) {
            xM += vxMps * h;
            yM += vyMps * h;
            thetaRad = wrap(thetaRad + omegaRadPerS * h);
            double tr = (dec.turretRad - turretSensorRad) / TURRET_TAU_S + dec.turretRateRadPerS;
            tr = clamp(tr, TURRET_RATE_MAX);
            turretRateRadPerS = tr;
            turretSensorRad += tr * h;
            double hr = clamp((dec.hoodRad - hoodSensorRad) / HOOD_TAU_S, HOOD_RATE_MAX);
            hoodRateRadPerS = hr;
            hoodSensorRad += hr * h;
            if (hoodSensorRad > QbConfig.Hood.STOP_HIGH_RAD) {
                hoodSensorRad = QbConfig.Hood.STOP_HIGH_RAD;
            } else if (hoodSensorRad < QbConfig.Hood.STOP_LOW_RAD) {
                hoodSensorRad = QbConfig.Hood.STOP_LOW_RAD;
            }
            double wr = clamp((dec.wheelRadPerS - wheelRadPerS) / WHEEL_TAU_S, WHEEL_ACCEL_MAX);
            wheelRadPerS += wr * h;
            tS += h;
        }
    }

    private void fillInputs(Spot spot) {
        in.reset();
        in.tNowS = tS;
        in.poseValid = true;
        in.xM = xM + poseBiasX;
        in.yM = yM + poseBiasY;
        in.thetaRad = wrap(thetaRad + poseBiasT);
        in.velocityValid = true;
        double sp = Math.sqrt(vxMps * vxMps + vyMps * vyMps);
        double sv = sigmaVelMps + sigmaVelRel * sp;
        in.vxMps = vxMps + rigRng.gaussian(sv);
        in.vyMps = vyMps + rigRng.gaussian(sv);
        in.omegaRadPerS = omegaRadPerS + rigRng.gaussian(StrictMath.toRadians(1.0));
        in.axMps2 = 0;
        in.ayMps2 = 0;
        in.alphaRadPerS2 = 0;
        in.velSdMps = sv;
        in.omegaSdRadPerS = StrictMath.toRadians(1.0);
        in.covXX = sigmaPosM * sigmaPosM;
        in.covXY = 0;
        in.covYY = sigmaPosM * sigmaPosM;
        in.covTT = sigmaHeadingRad * sigmaHeadingRad;
        in.poseTrusted = true;
        in.headingSuspect = false;
        in.fixAgeS = fixAgeS;
        in.drivenSinceFixM = 0;
        in.turretValid = true;
        in.turretRad = turretSensorRad;
        in.turretRateRadPerS = turretRateRadPerS;
        in.turretZeroValid = true;
        in.turretLimitRoomRad = QbConfig.Turret.SOFT_LIMIT_RAD - Math.abs(turretSensorRad);
        in.turretAgeS = 0;
        in.hoodFeedbackValid = true;
        in.hoodRad = hoodSensorRad;
        in.hoodRateRadPerS = hoodRateRadPerS;
        in.hoodStallRelease = false;
        in.hoodAgeS = 0;
        in.wheelValid = true;
        double wObs = wheelRadPerS * (1.0 + wheelBias + rigRng.gaussian(sigmaWheelLoopRel));
        in.wheelRadPerS = wObs;
        in.wheelVarRel = sigmaWheelBiasRel * sigmaWheelBiasRel + sigmaWheelLoopRel * sigmaWheelLoopRel;
        double accel = clamp((dec.wheelRadPerS - wheelRadPerS) / WHEEL_TAU_S, WHEEL_ACCEL_MAX);
        in.wheelAtReleaseRadPerS = wObs + accel * nominalTauS(spot.piece);
        in.wheelAgeS = 0;
        in.liftKnown = true;
        in.liftM = liftM;
        in.liftSpeedMps = 0;
        in.liftMoving = false;
        in.piece = known.piece;
        in.ballStaged = true;
        in.gateKnown = true;
        in.gatePhaseRad = 0;
        in.gateRateRadPerS = 0;
        in.gateFault = false;
        in.hiveTiltCode = known.hiveTiltCode;
        in.hiveMidTip = false;
        in.imuValid = true;
        in.pitchRad = 0;
        in.rollRad = 0;
        in.tiltRateRadPerS = 0;
        in.tiltRateWindowFull = false;
        in.imuFast = false;
        in.tiltUnknown = false;
        in.imuAgeS = 0.1;
        in.imuReadPeriodS = 0.5;
        in.readToWriteS = readToWriteS;
        in.pwmFrameS = QbTuning.Shot.SERVO_FRAME_S;
        in.loopOverrun = false;
        in.ehLost = false;
        in.batteryValid = true;
        in.batteryV = 12.6;
        in.holdFire = false;
        in.matchPhaseCode = MatchInputs.Phase.RUNNING.ordinal();
        in.opModeKindCode = MatchInputs.Kind.TELEOP.ordinal();
        in.timeLeftS = 100.0;
        in.surfaceRebuilding = false;
        in.cellTagsVisible = false;
        in.validate();
    }

    static double clamp(double v, double max) {
        return v > max ? max : (v < -max ? -max : v);
    }

    public static double wrap(double a) {
        double r = StrictMath.IEEEremainder(a, 2.0 * StrictMath.PI);
        return r;
    }

    /** The robot's shipped shot values, from QbConfig and QbTuning.Shot (what the robot believes). */
    public static final class RobotModel {
        private RobotModel() {
        }

        public static ShotTruthWorld.RobotValues robotValues() {
            ShotTruthWorld.RobotValues v = new ShotTruthWorld.RobotValues();
            v.massKg[0] = QbTuning.Shot.MASS_POLLEN_KG;
            v.massKg[1] = QbTuning.Shot.MASS_NECTAR_KG;
            v.diameterM[0] = FieldConfig.PIECE_POLLEN_DIAMETER_M;
            v.diameterM[1] = FieldConfig.PIECE_NECTAR_DIAMETER_M;
            v.cd[0] = QbTuning.Shot.CD_POLLEN;
            v.cd[1] = QbTuning.Shot.CD_NECTAR;
            v.clScale[0] = QbTuning.Shot.CL_SCALE_POLLEN;
            v.clScale[1] = QbTuning.Shot.CL_SCALE_NECTAR;
            v.spinDecayTauS[0] = QbTuning.Shot.SPIN_DECAY_TAU_S;
            v.spinDecayTauS[1] = QbTuning.Shot.SPIN_DECAY_TAU_S;
            v.inertiaFactor[0] = QbTuning.Shot.INERTIA_FACTOR_POLLEN;
            v.inertiaFactor[1] = QbTuning.Shot.INERTIA_FACTOR_NECTAR;
            v.eta0[0] = QbTuning.Shot.ETA0_POLLEN;
            v.eta0[1] = QbTuning.Shot.ETA0_NECTAR;
            v.eta1[0] = QbTuning.Shot.ETA1_POLLEN;
            v.eta1[1] = QbTuning.Shot.ETA1_NECTAR;
            v.eta2[0] = QbTuning.Shot.ETA2_POLLEN;
            v.eta2[1] = QbTuning.Shot.ETA2_NECTAR;
            v.eta3[0] = QbTuning.Shot.ETA3_POLLEN;
            v.eta3[1] = QbTuning.Shot.ETA3_NECTAR;
            v.eta4[0] = QbTuning.Shot.ETA4_POLLEN;
            v.eta4[1] = QbTuning.Shot.ETA4_NECTAR;
            v.spinEta[0] = QbTuning.Shot.SPIN_ETA_POLLEN;
            v.spinEta[1] = QbTuning.Shot.SPIN_ETA_NECTAR;
            v.dAlphaRad[0] = StrictMath.toRadians(QbTuning.Shot.DALPHA_POLLEN_DEG);
            v.dAlphaRad[1] = StrictMath.toRadians(QbTuning.Shot.DALPHA_NECTAR_DEG);
            v.dPsiRad = StrictMath.toRadians(QbTuning.Shot.DPSI_DEG);
            v.gMps2 = QbTuning.Shot.EVENT_G;
            v.rhoKgM3 = airDensity(QbTuning.Shot.EVENT_ELEVATION_M, QbTuning.Shot.EVENT_TEMP_C);
            v.r1M = 0.5 * QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M;
            v.r2M = 0.5 * QbConfig.Shooter.ROLLER_DIAMETER_M;
            v.rollerPerMain = QbConfig.Shooter.ROLLER_PER_MAIN_RATIO;
            v.inertiaMainKgM2 = QbConfig.Shooter.INERTIA_MAIN_KG_M2;
            v.feedDownMps = QbTuning.Shot.FEED_DOWN_MPS;
            v.feedRaisedMps = QbTuning.Shot.FEED_RAISED_MPS;
            return v;
        }

        /** SHOT-PHYSICS.md 6.4, computed here on its own (not through the robot's AirSpec). */
        public static double airDensity(double elevationM, double tempC) {
            double p = 101325.0 * StrictMath.pow(1.0 - 2.25577e-5 * elevationM, 5.25588);
            return p / (287.05 * (tempC + 273.15));
        }

        public static double cmdToReleaseS(int piece) {
            return piece == ShotTruthWorld.POLLEN ? QbTuning.Shot.CMD_TO_RELEASE_POLLEN_S
                    : QbTuning.Shot.CMD_TO_RELEASE_NECTAR_S;
        }

        /** Feed speed by lift state: down below 1 cm, else raised (SHOT-PHYSICS.md 5.1). */
        public static double feedMps(double liftM) {
            return liftM < 0.01 ? QbTuning.Shot.FEED_DOWN_MPS : QbTuning.Shot.FEED_RAISED_MPS;
        }

        /** The truth launch on Queen Bee's geometry (turret axis, main shaft, pinch). */
        public static TruthLaunch truthLaunch() {
            TruthLaunch t = new TruthLaunch(QbConfig.Turret.AXIS_X_M, -QbConfig.Shooter.MAIN_SHAFT_X_M,
                    QbConfig.Shooter.MAIN_SHAFT_Z_M);
            t.restGapM = QbConfig.Shooter.REST_GAP_M;
            t.floatMaxM = QbConfig.Shooter.FLOAT_MAX_M;
            t.releaseCompressionM = QbTuning.Shot.RELEASE_COMPRESSION_M;
            return t;
        }
    }
}
