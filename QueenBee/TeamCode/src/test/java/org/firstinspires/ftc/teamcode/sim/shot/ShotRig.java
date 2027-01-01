package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.shot.KickerFeed;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.shot.ShotInputs;

/**
 * One robot at a spot, its sensor noise, and the truth launch, flight, and contacts, around one {@link ShotPolicy}. <p>
 * {@link #shoot} draws a new ball and runs 20 ms loops until the policy fires; the ball then leaves after the
 * command-to-release time plus jitter, from the truth state at that time. A policy that never fires within {@link
 * #MAX_WAIT_S} is a refusal. <p> The plants and the sensor noise are [est]. The rig places the robot by range and
 * bearing from the CELL and ignores the field walls.
 */
public final class ShotRig {
    private static final ShotParams SHIPPED = new ShotParams();
    public static final double LOOP_S = 0.020;
    public static final double MAX_WAIT_S = 3.0;
    /** Sub-step of the truth robot and plants. */
    private static final double PLANT_DT_S = 0.002;

    public static final double TURRET_TAU_S = 0.04;
    public static final double TURRET_RATE_MAX = StrictMath.toRadians(300.0);
    public static final double HOOD_TAU_S = 0.05;
    public static final double HOOD_RATE_MAX = StrictMath.toRadians(200.0);
    public static final double WHEEL_TAU_S = 0.08;
    public static final double WHEEL_ACCEL_MAX = 250.0;
    public static final double WHEEL_IDLE_RAD_PER_S = 1500.0 * 2.0 * StrictMath.PI / 60.0;
    /** The truth's own, GUESS: it stays when the robot's {@code CMD_TO_RELEASE_*} is tuned. */
    public static final double CMD_TO_RELEASE_S = 0.15;
    public double sigmaPosM = 0.025;
    public double sigmaHeadingRad = StrictMath.toRadians(0.5);
    public double sigmaVelMps = 0.02;
    public double sigmaVelRel = 0.03;
    public double sigmaWheelBiasRel = 0.005;
    public double sigmaWheelLoopRel = 0.003;
    public double readToWriteS = 0.015;
    public double fixAgeS = 0.2;
    public double batteryV = 12.6;

    public final ShotTruthWorld world;
    public final CellContact.Cell cell;
    public final CellContact scene = new CellContact();
    private final CellContact empty = new CellContact();
    private final double[] released = new double[9];
    public final TruthLaunch launch;
    public final TruthFlight flight = new TruthFlight();
    public final Known known = new Known();
    private final ShotTruthWorld.Rng rigRng;

    public double tS;
    public double xM;
    public double yM;
    public double thetaRad;
    public double vxMps;
    public double vyMps;
    public double omegaRadPerS;
    /** As their sensors read them; the truth angles add the per-shot biases. */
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
    public double wheelBias;

    private ShotInputs in;
    private final ShotPolicy.Decision dec = new ShotPolicy.Decision();
    private final TruthLaunch.Mech mech = new TruthLaunch.Mech();
    private final CellContact.Result result = new CellContact.Result();

    public ShotRig(ShotTruthWorld world) {
        this.world = world;
        this.cell = fieldCell(HiveModel.FIT_AUD_UP);
        cell.addTo(scene, world.corCell, world.muCell);
        scene.add(new ContactShape.Ground(0.0, ShotTruthWorld.COR_TILE, ShotTruthWorld.MU_TILE));
        empty.add(new ContactShape.Ground(0.0, ShotTruthWorld.COR_TILE, ShotTruthWorld.MU_TILE));
        this.launch = RobotModel.truthLaunch();
        this.rigRng = new ShotTruthWorld.Rng(world.seed * 31L + 7L);
        known.alliance = 0;
        known.hiveTiltCode = HiveModel.FIT_AUD_UP;
    }

    /**
     * The red HIVE's up CELL from {@code FieldConfig}. The opening plane passes through the aim point, with the lip
     * where that plane meets {@code hive.cellLipZ}: the same anchor as the robot's {@code HiveModel.target}, or every
     * shot carries a fixed vertical bias. [MEASURE on a real CELL]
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

    public static final class Known {
        public int alliance;
        /** {@code HiveModel.FIT_*}. */
        public int hiveTiltCode;
        public BallType piece = BallType.POLLEN;
        public double tNowS;
        public int loop;
        public int shotsFired;
        /** The ball is on its way to the wheel: the policy keeps aiming but decides nothing. */
        public boolean feeding;
    }

    public static final class Spot {
        /** Turret axis to aim point, horizontal (m). */
        public double rangeM;
        /** Off the CELL's outward axis (rad); 0 = straight out. */
        public double bearingRad;
        /** The turret angle the heading leaves for the shot (rad); 0 = shooting rearward. */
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
        /** Where the ball was heading before it touched anything, as a film shows it; valid if {@link #headed}. */
        public boolean headed;
        public double headX;
        public double headY;
        public double headZ;
        public double predX;
        public double predY;
        public double predZ;
        public double exitMps;
        public double wheelAtReleaseRadPerS;
        public double gripShare;
        public int contacts;
        /** At the opening-plane crossing. */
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
            headed = false;
            predX = Double.NaN;
            predY = Double.NaN;
            predZ = Double.NaN;
            contacts = 0;
        }
    }

    public double aimX() {
        return cell.aimX;
    }

    public double aimY() {
        return cell.aimY;
    }

    public double aimZ() {
        return cell.aimZ;
    }

    /** From the CELL toward a shooter in front. */
    public double outwardAngleRad() {
        return StrictMath.atan2(cell.ny, cell.nx);
    }

    /** Places the truth robot at time 0. */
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

    /** The record is reused: copy what you keep. */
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
        known.feeding = false;
        known.tNowS = 0;
        policy.reset(known);
        in = policy.inputs();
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
                release(policy, spot, rec);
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

    /** The true command-to-release delay (s), before jitter. */
    public double nominalTauS(int piece) {
        return tauS(CMD_TO_RELEASE_S + world.releaseLateS[piece]);
    }

    private double tauS(double cmdToReleaseS) {
        return readToWriteS + cmdToReleaseS + RobotModel.lateS(liftM) + 0.5 * SHIPPED.servoFrameS;
    }

    private void release(ShotPolicy policy, Spot spot, ShotRecord rec) {
        double tau = nominalTauS(spot.piece) + world.shotGaussian(ShotTruthWorld.SIGMA_TAU_S);
        if (tau < 0.0) {
            tau = 0.0;
        }
        // the robot's loop aims on through the feed, as AimMachine does
        known.feeding = true;
        while (tau > LOOP_S) {
            advance(LOOP_S);
            tau -= LOOP_S;
            known.loop++;
            known.tNowS = tS;
            fillInputs(spot);
            policy.decide(known, in, dec);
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
        mech.feedMps = world.feedMps(liftM);
        launch.launch(world, ball, mech, flight);
        rec.exitMps = launch.exitMps;
        rec.wheelAtReleaseRadPerS = wheelRadPerS;
        rec.gripShare = launch.gripShare;
        wheelRadPerS = launch.omegaAfter;
        flight.save(released);
        double t0 = flight.tS;
        empty.flyCell(flight, cell, 4.0, result);
        rec.headed = result.crossed;
        rec.headX = result.crossX;
        rec.headY = result.crossY;
        rec.headZ = result.crossZ;
        flight.restore(released);
        flight.tS = t0;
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
            // the speed loop settles on what its sensor reads, so the sensor's bias lands in the true speed
            double wr = clamp((dec.wheelRadPerS - wheelRadPerS * (1.0 + wheelBias)) / WHEEL_TAU_S, WHEEL_ACCEL_MAX);
            wheelRadPerS += wr * h;
            tS += h;
        }
    }

    /** The wheel speed after {@code dt} through the plant's own lag, as the robot's observer predicts it. */
    private static double wheelAfter(double w, double target, double dt) {
        for (double t = 0.0; t < dt; t += PLANT_DT_S) {
            w += clamp((target - w) / WHEEL_TAU_S, WHEEL_ACCEL_MAX) * PLANT_DT_S;
        }
        return w;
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
        in.wheelAtReleaseRadPerS = wheelAfter(wObs, dec.wheelRadPerS, tauS(RobotModel.cmdToReleaseS(spot.piece)));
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
        in.pwmFrameS = SHIPPED.servoFrameS;
        in.loopOverrun = false;
        in.ehLost = false;
        in.batteryValid = true;
        in.batteryV = batteryV;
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

    /** What the robot believes, from QbConfig and QbTuning.Shot. */
    public static final class RobotModel {
        private RobotModel() {
        }

        public static ShotTruthWorld.RobotValues robotValues() {
            ShotTruthWorld.RobotValues v = new ShotTruthWorld.RobotValues();
            v.massKg[0] = SHIPPED.massPollenKg;
            v.massKg[1] = SHIPPED.massNectarKg;
            v.diameterM[0] = FieldConfig.PIECE_POLLEN_DIAMETER_M;
            v.diameterM[1] = FieldConfig.PIECE_NECTAR_DIAMETER_M;
            v.cd[0] = SHIPPED.cdPollen;
            v.cd[1] = SHIPPED.cdNectar;
            v.clScale[0] = SHIPPED.clScalePollen;
            v.clScale[1] = SHIPPED.clScaleNectar;
            v.spinDecayTauS[0] = SHIPPED.spinDecayTauS;
            v.spinDecayTauS[1] = SHIPPED.spinDecayTauS;
            v.inertiaFactor[0] = SHIPPED.inertiaFactorPollen;
            v.inertiaFactor[1] = SHIPPED.inertiaFactorNectar;
            v.eta0[0] = QbTuning.Shot.ETA0_POLLEN;
            v.eta0[1] = QbTuning.Shot.ETA0_NECTAR;
            v.eta1[0] = SHIPPED.eta1Pollen;
            v.eta1[1] = SHIPPED.eta1Nectar;
            v.eta2[0] = SHIPPED.eta2Pollen;
            v.eta2[1] = SHIPPED.eta2Nectar;
            v.eta3[0] = SHIPPED.eta3Pollen;
            v.eta3[1] = SHIPPED.eta3Nectar;
            v.eta4[0] = SHIPPED.eta4Pollen;
            v.eta4[1] = SHIPPED.eta4Nectar;
            v.spinEta[0] = SHIPPED.spinEtaPollen;
            v.spinEta[1] = SHIPPED.spinEtaNectar;
            v.dAlphaRad[0] = StrictMath.toRadians(QbTuning.Shot.DALPHA_POLLEN_DEG);
            v.dAlphaRad[1] = StrictMath.toRadians(QbTuning.Shot.DALPHA_NECTAR_DEG);
            v.dPsiRad = StrictMath.toRadians(QbTuning.Shot.DPSI_DEG);
            v.gMps2 = SHIPPED.eventG;
            v.rhoKgM3 = airDensity(SHIPPED.eventElevationM, SHIPPED.eventTempC);
            v.r1M = 0.5 * QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M;
            v.r2M = 0.5 * QbConfig.Shooter.ROLLER_DIAMETER_M;
            v.rollerPerMain = QbConfig.Shooter.ROLLER_PER_MAIN_RATIO;
            v.inertiaMainKgM2 = QbConfig.Shooter.INERTIA_MAIN_KG_M2;
            v.feedDownMps = SHIPPED.feedDownMps;
            v.feedRaisedMps = SHIPPED.feedRaisedMps;
            return v;
        }

        /** Independent of the robot's AirSpec. */
        public static double airDensity(double elevationM, double tempC) {
            double p = 101325.0 * StrictMath.pow(1.0 - 2.25577e-5 * elevationM, 5.25588);
            return p / (287.05 * (tempC + 273.15));
        }

        public static double cmdToReleaseS(int piece) {
            return piece == ShotTruthWorld.POLLEN ? QbTuning.Shot.CMD_TO_RELEASE_POLLEN_S
                    : QbTuning.Shot.CMD_TO_RELEASE_NECTAR_S;
        }

        /** The longer climb with the lift up. */
        public static double lateS(double liftM) {
            return new KickerFeed(SHIPPED).lateS(KickerFeed.raised(liftM), 1.0);
        }

        public static TruthLaunch truthLaunch() {
            TruthLaunch t = new TruthLaunch(QbConfig.Turret.AXIS_X_M, -QbConfig.Shooter.MAIN_SHAFT_X_M,
                    QbConfig.Shooter.MAIN_SHAFT_Z_M);
            t.restGapM = QbConfig.Shooter.REST_GAP_M;
            t.floatMaxM = QbConfig.Shooter.FLOAT_MAX_M;
            t.releaseCompressionM = SHIPPED.releaseCompressionM;
            return t;
        }
    }
}
