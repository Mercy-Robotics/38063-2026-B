package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Test;

import java.lang.reflect.Field;
import java.util.Arrays;

/**
 * The auto-spin races (TEST-PLAN.md 6.14; LOCALIZATION.md 6.6; M3-PLAN.md G17): each race on the straight route in
 * AUTO, seeds per set ({@code -Pqb.simSet=nightly}: every R at 50 seeds; the PR set: R1, R5, R8, and R9 at 10). Pass:
 * no turn in place in any seed (the {@link LocTruth} detector); every run ends driving its route inside the bands or
 * holding with exactly 0 drive power and one of the race's named reasons; R4 (the gyro guard forced off with
 * {@code DISABLE_GYRO_GUARD}) shows the spin. Gated until CORE phase B ({@code LocSimGate.WIRED}, G15).
 * <p>
 * R9: a drift too slow to reach {@code HEADING_SEED_TRIP_DEG} inside the run is under the seed check's limit by design
 * (6.4), so such a seed must only not spin. R2, R3, R4, and R6 are {@code @Ignore}d with their reasons (M3 review:
 * listed as ignored, not silently skipped); they wait for SPIN and SIM decisions in {@code docs/m3/M3-REPORT.md} 5.1.
 */
public class AutoSpinSimTest {
    /** AUTO seconds after START: the straight route takes about 3 s; the rest shows a late spin. */
    static final double RUN_S = 8.0;
    /** The START assert re-seeds the heading check, and the seed check needs 3 checks at 10 Hz: about 0.5 s (6.4). */
    static final double R9_CHECK_LAG_S = 0.5;

    @Before
    public void gate() {
        Assume.assumeTrue("LocSimGate.WIRED (CORE phase B)", LocTruth.wired());
    }

    private static int seeds() {
        return MatchRunner.seeds(10, 50);
    }

    private static void race(Scenarios.Race r) {
        Assume.assumeTrue(r + " runs nightly", r.inPrSet() || LocTruth.nightly());
        for (long seed = 1; seed <= seeds(); seed++) {
            Scenarios.LocRun run = Scenarios.race(r, seed, new SimKineticPort());
            Scenarios.runAuto(run, RUN_S);
            String what = r + " seed " + seed + " " + run.reasonsSeen + " (pos p95 " + run.truth.posErr.quantile(0.95)
                    + " m, drift " + Math.toDegrees(run.headingDriftRadPerS) + " deg/s)";
            assertFalse(what + ": turned in place at " + run.truth.turnedInPlaceAtS, run.truth.turnedInPlace);
            if (r == Scenarios.Race.R9 && Math.toDegrees(run.headingDriftRadPerS) * (RUN_S - R9_CHECK_LAG_S)
                    <= QbTuning.Loc.HEADING_SEED_TRIP_DEG) {
                continue; // under the seed check's limit for the whole run: by design it is not caught (6.4)
            }
            boolean drove = run.route.done() && run.route.legsTimedOut() == 0
                    && run.truth.posErr.quantile(0.95) <= 0.080;
            boolean held = run.probe.driveHold && run.drivePowerZero
                    && Arrays.asList(r.holds).contains(run.probe.holdReason);
            if (Scenarios.mustDrive(r, seed)) {
                assertTrue(what + ": drives its route in bands", drove);
            } else if (Scenarios.mustHold(r, seed)) {
                assertTrue(what + ": holds with 0 power and a named reason (" + run.probe.holdReason + ")", held);
            } else {
                assertTrue(what + ": drives or holds (" + run.probe.holdReason + ")", drove || held);
            }
        }
    }

    @Test
    public void r1HandsOnAtTheConfirm() {
        race(Scenarios.Race.R1);
    }

    @Ignore("M3-REPORT 5.1: holds on GATE_HEADING_OFF and START_POSE_NOT_SEEN after the 10 deg nudge; is the hold right"
            + " (user decision) or the expectation? SPIN and SIM")
    @Test
    public void r2BumpedAfterTheZero() {
        race(Scenarios.Race.R2);
    }

    @Ignore("M3-REPORT 5.1: drives 0.86 m off (seed 1): the START re-assert rebuilds T at the start heading after an INIT"
            + " zero, and nothing holds a robot turned while carried; SPIN, with PLACED (M6)")
    @Test
    public void r3CarriedInTheAir() {
        race(Scenarios.Race.R3);
    }

    @Test
    public void r5PlayDuringAZero() {
        race(Scenarios.Race.R5);
    }

    @Ignore("M3-REPORT 5.1: drives 3 m off (seed 1): turned by hand while the Pinpoint is down, then seeded on the"
            + " restarted reading; needs PLACED to pass again (6.6.7, M6) or an IMU moved-after-seed hold; SPIN")
    @Test
    public void r6RestartInInit() {
        race(Scenarios.Race.R6);
    }

    @Test
    public void r7RestartMidAuto() {
        race(Scenarios.Race.R7);
    }

    @Test
    public void r8ScatteredBadReads() {
        race(Scenarios.Race.R8);
    }

    @Test
    public void r9SlowDrift() {
        race(Scenarios.Race.R9);
    }

    @Test
    public void r10ImuFrozenDuringR1() {
        race(Scenarios.Race.R10);
    }

    /** R4, the control run: with the guard off the spin appears, so the race is real. */
    @Ignore("M3-REPORT 5.1: with only GyroGuard off, HeadingCheck and the gate still stop the spin (0 of 50); the"
            + " control must bypass every heading guard to prove the race; SIM")
    @Test
    public void r4GuardBypassedShowsTheSpin() throws Exception {
        Assume.assumeTrue("R4 runs nightly", LocTruth.nightly());
        Field f = Class.forName("org.firstinspires.ftc.teamcode.config.QbTuning$Loc").getField("DISABLE_GYRO_GUARD");
        boolean was = f.getBoolean(null);
        f.setBoolean(null, true);
        try {
            int spun = 0;
            int n = seeds();
            for (long seed = 1; seed <= n; seed++) {
                Scenarios.LocRun run = Scenarios.race(Scenarios.Race.R4, seed, new SimKineticPort());
                Scenarios.runAuto(run, RUN_S);
                spun += run.truth.turnedInPlace ? 1 : 0;
            }
            assertTrue("R4: the spin appears in some seed (" + spun + " of " + n + ")", spun > 0);
        } finally {
            f.setBoolean(null, was);
        }
    }
}
