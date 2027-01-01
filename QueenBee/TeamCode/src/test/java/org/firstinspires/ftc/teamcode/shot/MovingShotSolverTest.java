package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.junit.Test;

public class MovingShotSolverTest {
    static final double DEG = Math.PI / 180.0;

    /** The solver on the committed tunables with a scripted robot, shared by the solver tests. */
    static final class Rig {
        final ShotParams p;
        final ShotUncertainty unc;
        final ShotTrim trim;
        final CameraRelativeAim cam;
        final MovingShotSolver solver;
        final HiveModel hive = new HiveModel();
        final ShotInputs in = new ShotInputs();
        final ShotSolution sol = new ShotSolution();
        double t;

        Rig() {
            this(ShotFixtures.freshParams(), false);
        }

        Rig(ShotParams params, boolean matchLock) {
            p = params;
            unc = new ShotUncertainty(p);
            trim = new ShotTrim(p, matchLock);
            cam = new CameraRelativeAim(p);
            solver = new MovingShotSolver(p, ShotFixtures.hive(ShotParams.POLLEN), ShotFixtures.hive(ShotParams.NECTAR),
                    ShotFixtures.lob(), new LaunchModel(p, ShotFixtures.pollen(), ShotFixtures.nectar()), unc, trim,
                    cam);
            hive.setShotParams(p);
            hive.assume(TagMap.HIVE_RED, true);
            hive.target(Alliance.RED, 0L, in.target);
            healthy(BallType.POLLEN);
        }

        /** Every source healthy and fresh, robot still at the origin, the target our audience-up CELL. */
        Rig healthy(BallType piece) {
            in.poseValid = true;
            in.poseTrusted = true;
            in.velocityValid = true;
            in.fixAgeS = 0.1;
            in.turretValid = true;
            in.turretZeroValid = true;
            in.turretAgeS = 0.0;
            in.hoodFeedbackValid = true;
            in.hoodAgeS = 0.0;
            in.wheelValid = true;
            in.wheelAgeS = 0.0;
            in.liftKnown = true;
            in.liftM = QbConfig.Lift.SOFT_LOW_M;
            in.piece = piece;
            in.ballStaged = true;
            in.gateKnown = true;
            in.imuValid = true;
            in.imuReadPeriodS = 0.02;
            in.imuAgeS = 0.0;
            in.tiltRateWindowFull = true;
            in.readToWriteS = 0.015;
            in.pwmFrameS = 0.02;
            in.batteryValid = true;
            in.batteryV = 12.5;
            in.opModeKindCode = 4; // neither AUTO nor TELEOP: no match clock
            in.tNowS = t;
            return this;
        }

        /** The robot placed for a shot of range {@code rangeM} at approach angle {@code approachRad} off the CELL axis. */
        Rig at(double rangeM, double approachRad, double headingRad) {
            ShotTarget g = in.target;
            double nx = g.normal.x;
            double ny = g.normal.y;
            double nh = Math.hypot(nx, ny);
            double ox = nx / nh;
            double oy = ny / nh;
            double c = Math.cos(approachRad);
            double s = Math.sin(approachRad);
            double dx = c * ox - s * oy;
            double dy = s * ox + c * oy;
            in.xM = g.aim.x + rangeM * dx;
            in.yM = g.aim.y + rangeM * dy;
            in.thetaRad = headingRad;
            return this;
        }

        Rig moving(double vx, double vy, double omega) {
            in.vxMps = vx;
            in.vyMps = vy;
            in.omegaRadPerS = omega;
            return this;
        }

        /** The mechanisms exactly at the last command at release (turret tracking with the feedforward). */
        Rig settle() {
            double tau = solver.release.tauS;
            in.turretRateRadPerS = sol.turretRateRadPerS;
            in.turretRad = sol.turretRad - sol.turretRateRadPerS * tau;
            in.hoodRad = sol.hoodRad;
            in.hoodRateRadPerS = 0.0;
            in.wheelRadPerS = sol.wheelRadPerS;
            in.wheelAtReleaseRadPerS = sol.wheelRadPerS;
            return this;
        }

        /** One loop: time advances 20 ms, the pose moves with the velocity. */
        ShotSolution loop() {
            in.tNowS = t;
            solver.step(in, sol);
            t += 0.02;
            return sol;
        }

        /** {@code n} loops with the velocity leading but the pose fixed. */
        ShotSolution settleLoops(int n) {
            for (int i = 0; i < n; i++) {
                loop();
                settle();
            }
            loop();
            return sol;
        }
    }

    /**
     * The hood command's CAD-table elevation plus dAlpha is the solved launch angle, as ShotFit and the truth sim
     * define dAlpha. For NECTAR the table sits about 0.7 deg under the hood angle.
     */
    @Test
    public void theLaunchAngleIsTheTableElevationPlusDAlpha() {
        for (BallType piece : new BallType[] {BallType.POLLEN, BallType.OWN_NECTAR}) {
            ShotParams p = ShotFixtures.freshParams();
            int pc = piece == BallType.POLLEN ? ShotParams.POLLEN : ShotParams.NECTAR;
            if (pc == ShotParams.NECTAR) {
                p.dalphaNectarRad = 1.0 * Math.PI / 180.0;
            } else {
                p.dalphaPollenRad = -0.5 * Math.PI / 180.0;
            }
            Rig r = new Rig(p, false);
            r.healthy(piece);
            r.at(1.6, 0.0, 0.3);
            ShotSolution s = r.settleLoops(3);
            assertTrue(s.feasible);
            // still: the launch velocity is the shooter's own
            double v = Math.sqrt(s.launchVx * s.launchVx + s.launchVy * s.launchVy + s.launchVz * s.launchVz);
            double alphaS = Math.asin(s.launchVz / v);
            double fromHood = ReleaseGeometry.elevationRad(pc, s.hoodRad) + p.dalphaRad(pc);
            // within half a hood snap step of the table's slope (about 1)
            assertEquals(piece.name(), alphaS, fromHood, 0.6 * p.snapHoodRad);
            if (pc == ShotParams.NECTAR) {
                assertTrue("the NECTAR table is under the hood angle",
                        Math.abs(s.hoodRad - (alphaS - p.dalphaRad(pc))) > 0.3 * Math.PI / 180.0);
            }
        }
    }

    @Test
    public void stillShotSolvesAndChecks() {
        Rig r = new Rig().at(2.0, 0.0, 0.3);
        ShotSolution s = r.settleLoops(3);
        assertTrue("feasible: " + NoShotReason.name(NoShotReason.first(s.noShotBits)), s.feasible);
        assertTrue(s.verified);
        assertTrue(s.converged);
        assertTrue("miss " + s.missM, s.missM < 0.01);
        assertTrue("pMake " + s.pMake, s.pMake > 0.5);
        assertTrue(s.hoodRad >= QbConfig.Hood.SOFT_LOW_RAD && s.hoodRad <= QbConfig.Hood.SOFT_HIGH_RAD);
        assertTrue(s.thetaGRad > 15 * DEG && s.thetaGRad < 85 * DEG);
    }

    @Test
    public void coldThenWarmCandidateCounts() {
        Rig r = new Rig().at(2.0, 0.1, 0.0);
        ShotSolution s = r.loop();
        assertTrue(s.coldStart);
        int coldLookups = s.lookups;
        // 16 cold + 2 golden per pass, at most 3 passes
        assertTrue("cold lookups " + coldLookups, coldLookups >= 18 && coldLookups <= 54);
        assertEquals(0, coldLookups % 18);
        r.settle();
        s = r.loop();
        assertFalse(s.coldStart);
        assertTrue("warm lookups " + s.lookups, s.lookups >= 7 && s.lookups <= 27);
        assertEquals(0, s.lookups % 9);
    }

    @Test
    public void releaseFixedPointConvergesWithinThreePasses() {
        Rig r = new Rig().at(2.5, 0.3, 1.0);
        ShotSolution s = r.loop();
        assertTrue(s.converged);
        assertTrue(s.passes >= 1 && s.passes <= 3);
        assertTrue(r.solver.lastReleaseMoveM < r.p.releaseTolM);
    }

    @Test
    public void notConvergedRefusesWhenTheToleranceCannotBeMet() {
        ShotParams p = ShotFixtures.freshParams();
        p.releaseTolM = 0.0; // no move is ever small enough
        Rig r = new Rig(p, false).at(2.0, 0.2, 0.5);
        ShotSolution s = r.loop();
        assertFalse(s.feasible);
        assertTrue((s.noShotBits & NoShotReason.NOT_CONVERGED) != 0);
        assertEquals(3, s.passes);
    }

    @Test
    public void hysteresisKeepsTheElevationForSmallGains() {
        Rig r = new Rig().at(2.0, 0.0, 0.0);
        r.settleLoops(2);
        double theta = r.sol.thetaGRad;
        // a tiny move: the best might shift but not by 0.10 of score
        r.in.xM += 0.005;
        r.settle();
        r.loop();
        assertEquals(theta, r.sol.thetaGRad, 1e-12);
    }

    @Test
    public void snapsHoodToTheGridAndHoldsSmallWheelChanges() {
        Rig r = new Rig().at(1.8, 0.0, 0.0);
        ShotSolution s = r.settleLoops(2);
        double k = s.hoodRad / r.p.snapHoodRad;
        assertEquals(Math.rint(k), k, 1e-9);
        double w = s.wheelRadPerS;
        r.in.xM += 0.001; // a 1 mm move changes the wheel by far less than 0.2%
        r.settle();
        r.loop();
        assertEquals(w, r.sol.wheelRadPerS, 0.0);
    }

    @Test
    public void leadDeadZoneZeroesTinyVelocities() {
        Rig r = new Rig().at(2.0, 0.0, 0.0).moving(0.5 * ShotFixtures.params().sotmLeadDeadbandMps, 0.0, 0.0);
        r.loop();
        assertTrue(r.solver.release.still);
        assertEquals(0.0, r.solver.release.vx, 0.0);
        Rig q = new Rig().at(2.0, 0.0, 0.0).moving(0.3, 0.0, 0.0);
        q.loop();
        assertFalse(q.solver.release.still);
        assertTrue(q.solver.release.vx > 0.29);
    }

    @Test
    public void feedWindowLatchesTheTargetAndThePoseOffset() {
        Rig r = new Rig().at(2.0, 0.0, 0.0);
        r.settleLoops(2);
        double turret = r.sol.turretRad;
        r.solver.setFeedWindow(true);
        r.loop();
        // a CELL flip and a vision jump inside the window
        r.hive.assume(TagMap.HIVE_RED, false);
        r.hive.target(Alliance.RED, Long.MAX_VALUE / 2, r.in.target);
        r.in.xM += 0.20;
        r.loop();
        assertTrue(r.solver.latched);
        assertTrue(r.sol.feasible);
        assertEquals(turret, r.sol.turretRad, 0.5 * DEG);
        // the window closes: the next ball uses the new pose and target
        r.solver.setFeedWindow(false);
        r.loop();
        assertFalse(r.solver.latched);
        assertNotEquals(turret, r.sol.turretRad, 0.5 * DEG);
    }

    @Test
    public void runANudgeLowPassAndClamps() {
        // the check's real speed 3% over the model
        ShotParams p = ShotFixtures.freshParams();
        Rig r = new Rig(p, false).at(2.2, 0.0, 0.0).moving(0.3, 0.0, 0.0);
        r.loop();
        r.settle();
        double prev = 0.0;
        for (int i = 0; i < 400; i++) {
            r.loop();
            r.settle();
            double nv = r.solver.check.nudgeV[MovingShotSolver.SLOT_POLLEN];
            double np = r.solver.check.nudgePsi[MovingShotSolver.SLOT_POLLEN];
            assertTrue(Math.abs(nv) <= p.nudgeMaxVRel + 1e-12);
            assertTrue(Math.abs(np) <= p.nudgeMaxPsiRad + 1e-12);
            assertTrue("rate", Math.abs(nv - prev) <= p.nudgeRateVRel + 1e-12);
            prev = nv;
        }
        assertEquals(0.015, p.nudgeMaxVRel, 1e-12);
        assertEquals(0.5 * DEG, p.nudgeMaxPsiRad, 1e-12);
        assertEquals(0.15, p.nudgeTauS, 1e-12);
    }

    @Test
    public void unknownPieceSolvesBothWithOneWheelSpeed() {
        Rig r = new Rig().at(1.8, 0.0, 0.0);
        r.healthy(BallType.UNKNOWN);
        r.loop();
        r.settle();
        ShotSolution s = r.loop();
        assertTrue(r.solver.lastUnknown);
        assertTrue(s.feasible);
        assertEquals(BallType.UNKNOWN, s.piece);
        assertTrue(Double.isFinite(r.solver.check.pMakePollen));
        assertTrue(Double.isFinite(r.solver.check.pMakeNectar));
        assertEquals(Math.min(r.solver.check.pMakePollen, r.solver.check.pMakeNectar), s.pMake, 1e-12);
        // run A skipped: two runs B only
        assertTrue(s.rk4Steps <= 500);
        assertEquals(0.0, s.biasLatA, 0.0);
        // the shared wheel lies between the two pieces' own wheels
        Rig pol = new Rig().at(1.8, 0.0, 0.0);
        pol.settleLoops(1);
        Rig nec = new Rig().at(1.8, 0.0, 0.0);
        nec.healthy(BallType.OWN_NECTAR);
        nec.settleLoops(1);
        double lo = Math.min(pol.sol.wheelRadPerS, nec.sol.wheelRadPerS);
        double hi = Math.max(pol.sol.wheelRadPerS, nec.sol.wheelRadPerS);
        assertTrue(s.wheelRadPerS >= lo * 0.99 && s.wheelRadPerS <= hi * 1.01);
    }

    /** The one speed for an unknown piece gives the worse piece at least the chance that the mean speed would. */
    @Test
    public void theSharedWheelIsNoWorseThanTheMean() {
        for (double range = 1.2; range < 3.3; range += 0.2) {
            double[] own = new double[2];
            for (int i = 0; i < 2; i++) {
                Rig one = new Rig().at(range, 0.0, 0.0);
                one.healthy(i == 0 ? BallType.POLLEN : BallType.OWN_NECTAR);
                own[i] = one.settleLoops(1).wheelRadPerS;
            }
            Rig r = new Rig().at(range, 0.0, 0.0);
            r.healthy(BallType.UNKNOWN);
            r.settleLoops(3);
            double shared = r.sol.pMake;
            r.settle();
            r.in.wheelRadPerS = 0.5 * (own[0] + own[1]);
            r.in.wheelAtReleaseRadPerS = r.in.wheelRadPerS;
            assertTrue("range " + range + ": " + shared + " under " + r.loop().pMake, shared >= r.sol.pMake - 0.01);
        }
    }

    /** A still robot with 0.1 deg of hood noise, whose rate is the difference of two readings, keeps its P(make). */
    @Test
    public void hoodNoiseDoesNotReadAsAMiss() {
        for (BallType piece : new BallType[] {BallType.UNKNOWN, BallType.POLLEN, BallType.OWN_NECTAR}) {
            for (double range = 1.2; range < 3.3; range += 0.2) {
                Rig r = new Rig().at(range, 0.0, 0.0);
                r.healthy(piece);
                double steady = r.settleLoops(20).pMake;
                for (int i = 0; i < 20; i++) {
                    r.settle();
                    double side = i % 2 == 0 ? 0.1 * DEG : -0.1 * DEG;
                    r.in.hoodRad += side;
                    r.in.hoodRateRadPerS = 2.0 * side / 0.02;
                    double noisy = r.loop().pMake;
                    assertTrue(piece + " at " + range + " m: " + steady + " to " + noisy, noisy >= 0.9 * steady);
                }
            }
        }
    }

    @Test
    public void liftAdviceEveryEighthLoopNeverColdOrUnknown() {
        Rig r = new Rig().at(2.0, 0.0, 0.0);
        int ran = 0;
        for (int i = 0; i < 32; i++) {
            r.loop();
            r.settle();
            if (r.solver.liftAdviceRan) {
                ran++;
                assertFalse(r.solver.lastCold);
                assertFalse(r.solver.lastUnknown);
            }
        }
        assertEquals(4, ran);
        // an UNKNOWN head: the advice slot moves on
        Rig u = new Rig().at(2.0, 0.0, 0.0);
        u.healthy(BallType.UNKNOWN);
        for (int i = 0; i < 16; i++) {
            u.loop();
            u.settle();
            assertFalse(u.solver.liftAdviceRan);
        }
    }

    @Test
    public void swapSurfaceTakesEffectAtTheNextLoopWithAColdStart() {
        Rig r = new Rig().at(2.0, 0.0, 0.0);
        r.settleLoops(2);
        ShotSurface coarse = ShotFixtures.coarse(ShotParams.POLLEN);
        r.solver.swapSurface(MovingShotSolver.SLOT_POLLEN, coarse);
        assertTrue(r.solver.surface(MovingShotSolver.SLOT_POLLEN) != coarse);
        r.loop();
        assertTrue(r.solver.surface(MovingShotSolver.SLOT_POLLEN) == coarse);
        assertTrue(r.sol.coldStart);
    }

    @Test
    public void aStillVolleyKeepsOneAimAndAMovingOneIsCorrected() {
        Rig r = new Rig().at(2.0, 0.0, 0.0);
        r.settleLoops(2);
        r.solver.setFeedWindow(true); // ShotStep holds it through a still volley
        r.loop();
        double turret = r.sol.turretRad;
        double theta = r.sol.thetaGRad;
        for (int k = 0; k < 20; k++) {
            r.in.xM += k % 2 == 0 ? 0.02 : -0.02; // fix noise
            r.loop();
            assertEquals(turret, r.sol.turretRad, 0.05 * DEG);
            assertEquals(theta, r.sol.thetaGRad, 1e-9);
        }
        r.solver.setFeedWindow(false);
        r.in.vxMps = 0.4;
        r.loop();
        assertTrue("leads the robot's own motion", Math.abs(r.sol.turretRad - turret) > 2.0 * DEG);
    }

    @Test
    public void theNextBallTypeKeepsTheElevation() {
        Rig r = new Rig().at(2.0, 0.0, 0.0);
        r.settleLoops(2);
        double theta = r.sol.thetaGRad;
        r.in.piece = BallType.OWN_NECTAR;
        r.loop();
        assertFalse(r.sol.coldStart);
        assertEquals(theta, r.sol.thetaGRad, 2.0 * DEG);
    }

    @Test
    public void withNoCellTheTurretStillFacesTheHive() {
        Rig r = new Rig().at(2.0, 0.0, 0.0);
        r.settleLoops(2);
        double track = r.sol.trackRad;
        r.in.target.clear();
        r.loop();
        assertFalse(r.sol.feasible);
        assertEquals(track, r.sol.trackRad, 25.0 * DEG);
    }
}
