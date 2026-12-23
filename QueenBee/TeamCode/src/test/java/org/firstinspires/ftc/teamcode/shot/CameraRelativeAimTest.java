package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

public class CameraRelativeAimTest {
    private static final double DEG = Math.PI / 180.0;

    /** The camera vector as localization fills it: from the true lens at capture ({@code age} ago) to the aim. */
    static void seeTags(HiveModel hive, ShotInputs truth, double age) {
        seeTags(hive, truth, age, new Vec3());
    }

    /** With a scratch vector (allocation-free). */
    static void seeTags(HiveModel hive, ShotInputs truth, double age, Vec3 off) {
        double th = truth.thetaRad - truth.omegaRadPerS * age;
        double psi = truth.turretRad - truth.turretRateRadPerS * age;
        double bx = QbConfig.Turret.AXIS_X_M + Math.cos(psi) * QbConfig.Limelight.LENS_X_M
                - Math.sin(psi) * QbConfig.Limelight.LENS_Y_M;
        double by = QbConfig.Turret.AXIS_Y_M + Math.sin(psi) * QbConfig.Limelight.LENS_X_M
                + Math.cos(psi) * QbConfig.Limelight.LENS_Y_M;
        double lensX = truth.xM - truth.vxMps * age + Math.cos(th) * bx - Math.sin(th) * by;
        double lensY = truth.yM - truth.vyMps * age + Math.sin(th) * bx + Math.cos(th) * by;
        double lensZ = QbConfig.Limelight.LENS_Z_M + (truth.liftKnown ? truth.liftM : 0.0);
        double out = hive.audUp(TagMap.HIVE_RED) ? -FieldConfig.HIVE_TAG_ROW_UP_OUT_M : FieldConfig.HIVE_TAG_ROW_UP_OUT_M;
        assertTrue(hive.tagToAimField(Alliance.RED, off));
        truth.camAimX = HiveModel.hiveX(TagMap.HIVE_RED) - lensX + off.x;
        truth.camAimY = 0.5 * FieldConfig.FIELD_SIZE_M + out - lensY + off.y;
        truth.camAimZ = FieldConfig.HIVE_TAG_ROW_UP_Z_M - lensZ + off.z;
        truth.camAgeS = age;
        truth.camCaptureS = truth.tNowS - age;
        truth.cellTagsVisible = true;
    }

    private static void sameAimPoint(double aimZ, double bias, boolean aud) {
        ShotParams p = ShotFixtures.freshParams();
        p.aimBiasLongM = bias;
        HiveModel hive = new HiveModel();
        hive.setShotParams(p);
        hive.setAim(aimZ, FieldConfig.HIVE_AIM_OUT_M);
        hive.assume(TagMap.HIVE_RED, aud);
        ShotInputs in = new ShotInputs();
        hive.target(Alliance.RED, 0L, in.target);
        in.xM = 1.6;
        in.yM = aud ? 0.6 : 3.0;
        in.thetaRad = 0.7;
        in.turretRad = -0.4;
        in.turretRateRadPerS = 0.8;
        in.vxMps = 0.3;
        in.vyMps = -0.2;
        in.omegaRadPerS = 0.5;
        in.liftKnown = true;
        in.liftM = 0.03;
        in.velocityValid = true;
        in.turretValid = true;
        in.tNowS = 5.0;
        CameraRelativeAim cam = new CameraRelativeAim(p);
        seeTags(hive, in, 0.1);
        Vec3 d = new Vec3();
        double px = in.xM + 0.05;
        double py = in.yM - 0.08;
        double pz = 0.42;
        assertTrue(cam.aimVector(in, px, py, pz, d));
        assertEquals(in.target.aim.x, px + d.x, 0.001);
        assertEquals(in.target.aim.y, py + d.y, 0.001);
        assertEquals(in.target.aim.z, pz + d.z, 0.001);
    }

    @Test
    public void sameAimPointAsTheFieldModel() {
        sameAimPoint(FieldConfig.HIVE_AIM_Z_M, ShotParams.defaults().aimBiasLongM, true);
        sameAimPoint(FieldConfig.HIVE_AIM_Z_M, ShotParams.defaults().aimBiasLongM, false);
        sameAimPoint(FieldConfig.HIVE_AIM_Z_M + 0.04, ShotParams.defaults().aimBiasLongM, true);
        sameAimPoint(FieldConfig.HIVE_AIM_Z_M, 0.03, true);
        sameAimPoint(FieldConfig.HIVE_AIM_Z_M - 0.02, 0.0, false);
    }

    @Test
    public void untrustedPoseAimsWithinHalfADegree() {
        // the truth: a trusted pose
        MovingShotSolverTest.Rig truth = new MovingShotSolverTest.Rig().at(2.0, 0.2, 0.5);
        truth.settleLoops(3);
        assertTrue(truth.sol.feasible);
        // the same robot with its fused position 0.25 m off and untrusted, the tags fresh
        MovingShotSolverTest.Rig cam = new MovingShotSolverTest.Rig().at(2.0, 0.2, 0.5);
        double x0 = cam.in.xM;
        double y0 = cam.in.yM;
        for (int i = 0; i < 5; i++) {
            // localization sees the tags from the true robot (the mechanisms as they are now)
            cam.in.xM = x0;
            cam.in.yM = y0;
            cam.in.tNowS = cam.t;
            seeTags(cam.hive, cam.in, 0.05);
            // the fused position is off and untrusted
            cam.in.poseTrusted = false;
            cam.in.xM = x0 + 0.25;
            cam.in.yM = y0 - 0.10;
            cam.loop();
            cam.settle();
        }
        assertTrue(cam.solver.usedCameraAim);
        assertTrue(cam.sol.feasible);
        assertEquals(truth.sol.turretRad, cam.sol.turretRad, 0.5 * DEG);
        // elevations may differ: the camera's spread differs from the pose's
        assertTrue("miss " + cam.sol.missM, cam.sol.missM < 0.01);
        // the same position error without the camera misses the aim by far more
        MovingShotSolverTest.Rig blind = new MovingShotSolverTest.Rig().at(2.0, 0.2, 0.5);
        blind.in.xM += 0.25;
        blind.in.yM -= 0.10;
        blind.settleLoops(3);
        assertTrue(Math.abs(blind.sol.turretRad - truth.sol.turretRad) > 2 * DEG);
    }

    @Test
    public void freshnessAgeAndMidTip() {
        ShotParams p = ShotFixtures.freshParams();
        assertEquals(0.15, p.camAimMaxAgeS, 0.0);
        assertEquals(0.90, p.camAimMinP, 0.0);
        CameraRelativeAim cam = new CameraRelativeAim(p);
        ShotInputs in = new ShotInputs();
        in.cellTagsVisible = true;
        in.camAgeS = 0.1;
        in.velocityValid = true;
        in.turretValid = true;
        assertTrue(cam.fresh(in));
        assertTrue(cam.active(in)); // pose untrusted by default
        in.poseTrusted = true;
        assertFalse(cam.active(in));
        in.poseTrusted = false;
        in.camAgeS = 0.16;
        assertFalse(cam.fresh(in));
        in.camAgeS = 0.1;
        in.hiveMidTip = true; // TAG_ON_MOVING_CELL
        assertFalse(cam.fresh(in));
        assertFalse(cam.aimVector(in, 0, 0, 0, new Vec3()));
        in.hiveMidTip = false;
        in.camAimX = Double.NaN;
        assertFalse(cam.fresh(in));
        in.camAimX = 1.0;
        in.cellTagsVisible = false;
        assertFalse(cam.fresh(in));
        in.cellTagsVisible = true;
        in.velocityValid = false;
        assertFalse(cam.aimVector(in, 0, 0, 0, new Vec3()));
    }

    @Test
    public void crossCheckFlagsBearingAndRange() {
        ShotParams p = ShotFixtures.freshParams();
        assertEquals(1.5 * DEG, p.aimXcheckRad, 1e-12);
        assertEquals(0.10, p.aimXcheckRangeM, 0.0);
        CameraRelativeAim cam = new CameraRelativeAim(p);
        ShotInputs in = new ShotInputs();
        in.cellTagsVisible = true;
        in.camAgeS = 0.0;
        in.velocityValid = true;
        in.turretValid = true;
        in.poseTrusted = true;
        // robot and release at the origin: the camera sees the aim 2 m along +x
        Vec3 lens = new Vec3();
        cam.lensAtCapture(in, lens);
        in.camAimX = 2.0 - lens.x;
        in.camAimY = -lens.y;
        in.camAimZ = 1.0 - lens.z;
        assertTrue(cam.crossCheck(in, 0, 0, 0, 2.0, 0.0, 1.0));
        assertEquals(0.0, cam.extraAzRad, 0.0);
        double a = 1.4 * DEG;
        assertTrue(cam.crossCheck(in, 0, 0, 0, 2.0 * Math.cos(a), 2.0 * Math.sin(a), 1.0));
        a = 1.6 * DEG;
        assertFalse(cam.crossCheck(in, 0, 0, 0, 2.0 * Math.cos(a), 2.0 * Math.sin(a), 1.0));
        assertEquals(a, cam.extraAzRad, 1e-9);
        assertTrue(cam.crossCheck(in, 0, 0, 0, 2.09, 0.0, 1.0));
        assertFalse(cam.crossCheck(in, 0, 0, 0, 2.11, 0.0, 1.0));
        assertEquals(0.11, cam.extraRangeM, 1e-9);
        // stale tags: no check, agrees
        in.camAgeS = 1.0;
        assertTrue(cam.crossCheck(in, 0, 0, 0, 3.0, 1.0, 1.0));
    }

    /** Loops with the tags seen fresh each loop, the camera's vector turned by {@code headingErrRad}. */
    private static void loopsSeeing(MovingShotSolverTest.Rig r, int n, double headingErrRad) {
        double c = Math.cos(headingErrRad);
        double sn = Math.sin(headingErrRad);
        for (int i = 0; i <= n; i++) {
            r.in.tNowS = r.t;
            seeTags(r.hive, r.in, 0.02);
            double ax = r.in.camAimX;
            double ay = r.in.camAimY;
            r.in.camAimX = c * ax - sn * ay;
            r.in.camAimY = sn * ax + c * ay;
            r.loop();
            r.settle();
        }
    }

    @Test
    public void solverCrossCheckLowersPMake() {
        MovingShotSolverTest.Rig ok = new MovingShotSolverTest.Rig().at(2.0, 0.1, 0.3);
        loopsSeeing(ok, 3, 0.0);
        assertTrue(ok.solver.crossCheckAgree);
        assertFalse(ok.solver.usedCameraAim);
        MovingShotSolverTest.Rig bad = new MovingShotSolverTest.Rig().at(2.0, 0.1, 0.3);
        loopsSeeing(bad, 3, 3 * DEG);
        assertFalse(bad.solver.crossCheckAgree);
        assertTrue(bad.sol.pMake + " vs " + ok.sol.pMake, bad.sol.pMake < ok.sol.pMake);
        assertTrue(bad.sol.sigmaLat > ok.sol.sigmaLat);
    }
}
