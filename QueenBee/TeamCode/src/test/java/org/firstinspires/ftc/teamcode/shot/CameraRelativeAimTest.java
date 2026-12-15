package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/**
 * CameraRelativeAim (SHOT-PHYSICS.md 7.4, 11.3, 11.4; M4-PLAN.md G23, G27): the camera vector names the same aim point
 * as the field model within 1 mm (default and changed {@code hive.aimZ} and AIM_BIAS_LONG_M, with motion since capture);
 * with the pose untrusted the solver's turret lands within 0.5 deg of the trusted solution; CAM_AIM_MIN_P 0.90; mid-tip
 * blocks; the cross-check flags 1.5 deg / 0.10 m.
 */
public class CameraRelativeAimTest {
    private static final double DEG = Math.PI / 180.0;

    /**
     * Fills the inputs' camera vector as localization would: the true lens at capture (the pose pushed back by the
     * motion over {@code age}) to the up CELL's tag plate, plus HiveModel's tag-to-aim offset.
     */
    static void seeTags(CameraRelativeAim cam, HiveModel hive, ShotInputs truth, double age) {
        seeTags(cam, hive, truth, age, new Vec3(), new Vec3(), new Vec3(), new Vec3());
    }

    /** {@link #seeTags} with caller scratch vectors (allocation-free). */
    static void seeTags(CameraRelativeAim cam, HiveModel hive, ShotInputs truth, double age, Vec3 lens,
                        Vec3 lensToTag, Vec3 off, Vec3 aim) {
        double xc = truth.xM - truth.vxMps * age;
        double yc = truth.yM - truth.vyMps * age;
        double thc = truth.thetaRad - truth.omegaRadPerS * age;
        double psic = truth.turretRad - truth.turretRateRadPerS * age;
        cam.lensInField(xc, yc, thc, psic, truth.liftKnown ? truth.liftM : 0.0, lens);
        boolean aud = hive.audUp(TagMap.HIVE_RED);
        double tagY = 0.5 * FieldConfig.FIELD_SIZE_M + (aud ? -1.0 : 1.0) * FieldConfig.HIVE_TAG_ROW_UP_OUT_M;
        lensToTag.set(HiveModel.hiveX(TagMap.HIVE_RED) - lens.x, tagY - lens.y,
                FieldConfig.HIVE_TAG_ROW_UP_Z_M - lens.z);
        if (!hive.tagToAimField(Alliance.RED, off)) {
            throw new AssertionError("no tag-to-aim offset");
        }
        CameraRelativeAim.camAimFromTag(lensToTag, off, aim);
        truth.camAimX = aim.x;
        truth.camAimY = aim.y;
        truth.camAimZ = aim.z;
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
        seeTags(cam, hive, in, 0.1);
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
            seeTags(cam.cam, cam.hive, cam.in, 0.05);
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
        // the check, run toward the camera's aim point, crosses at the true aim (the elevation may differ: the camera's
        // spread differs from the pose's, so the robustness score can pick another one)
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
        CameraRelativeAim cam = new CameraRelativeAim(p, 0.0, 0.0, 0.0, 0.0, 0.0);
        ShotInputs in = new ShotInputs();
        in.cellTagsVisible = true;
        in.camAgeS = 0.0;
        in.velocityValid = true;
        in.turretValid = true;
        in.poseTrusted = true;
        // the lens at the robot origin; the release at the origin; the camera sees the aim 2 m along +x
        in.camAimX = 2.0;
        in.camAimZ = 1.0;
        assertTrue(cam.crossCheck(in, 0, 0, 0, 2.0, 0.0, 1.0));
        assertEquals(0.0, cam.extraAzRad, 0.0);
        // 1.4 deg off: agrees
        double a = 1.4 * DEG;
        assertTrue(cam.crossCheck(in, 0, 0, 0, 2.0 * Math.cos(a), 2.0 * Math.sin(a), 1.0));
        // 1.6 deg off: flagged, the azimuth inflated by the difference
        a = 1.6 * DEG;
        assertFalse(cam.crossCheck(in, 0, 0, 0, 2.0 * Math.cos(a), 2.0 * Math.sin(a), 1.0));
        assertEquals(a, cam.extraAzRad, 1e-9);
        // range 0.09 m off agrees, 0.11 m off is flagged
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
            seeTags(r.cam, r.hive, r.in, 0.02);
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
        // localization turned the tag vector into the field frame with a heading 3 deg off
        MovingShotSolverTest.Rig bad = new MovingShotSolverTest.Rig().at(2.0, 0.1, 0.3);
        loopsSeeing(bad, 3, 3 * DEG);
        assertFalse(bad.solver.crossCheckAgree);
        assertTrue(bad.sol.pMake + " vs " + ok.sol.pMake, bad.sol.pMake < ok.sol.pMake);
        assertTrue(bad.sol.sigmaLat > ok.sol.sigmaLat);
    }
}
