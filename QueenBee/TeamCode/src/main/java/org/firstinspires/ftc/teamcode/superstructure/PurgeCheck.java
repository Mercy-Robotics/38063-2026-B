package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.QbTuning.Indexer;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The purge check's pass or fail (proposal/sensors.md re-anchor rule 3). For the whole {@link Indexer#PURGE_SEC}, with the
 * visor closed, the gate open, and the intake, indexer, kicker, and flywheel forward, it passes only if:
 * <ul>
 *   <li>S1 stays off and S2 shows no edge (any S2 edge is a shot and goes through the shot table instead),</li>
 *   <li>the flywheel shows no dip or spike, and</li>
 *   <li>the intake and indexer currents stay within {@link Indexer#PURGE_CURRENT_MARGIN_A} of their no-load baselines. A ball
 *       wedged and slipping in the lane loads the motor above baseline even when it does not trip the over-current alert.</li>
 * </ul>
 * A missing current reading (NaN) fails it: the check cannot prove the lane is empty. Readings in the first
 * {@link Indexer#PURGE_CURRENT_SKIP_SEC} are skipped (motor start-up). Pure Java.
 */
@PortedFrom("skeleton:logic/indexer/PurgeCheck.java")
public final class PurgeCheck {
    private double startSec = Double.NaN;
    private boolean dirty;
    private String reason = "";

    public void start(double nowSec) {
        startSec = nowSec;
        dirty = false;
        reason = "";
    }

    /** One loop of the purge. Currents in amps (NaN if not read). */
    public void sample(double nowSec, boolean s1Activity, boolean s2Edge, boolean flywheelEvent, double intakeA, double indexerA) {
        if (s1Activity) {
            fail("S1 saw a ball");
        }
        if (s2Edge) {
            fail("S2 edge (a shot)");
        }
        if (flywheelEvent) {
            fail("flywheel dip or spike");
        }
        if (Double.isNaN(startSec) || nowSec - startSec < Indexer.PURGE_CURRENT_SKIP_SEC) {
            return;
        }
        if (Double.isNaN(intakeA) || Double.isNaN(indexerA)) {
            fail("no current reading");
        } else if (intakeA > Indexer.PURGE_INTAKE_BASELINE_A + Indexer.PURGE_CURRENT_MARGIN_A) {
            fail("intake current over baseline");
        } else if (indexerA > Indexer.PURGE_INDEXER_BASELINE_A + Indexer.PURGE_CURRENT_MARGIN_A) {
            fail("indexer current over baseline");
        }
    }

    private void fail(String why) {
        if (!dirty) {
            reason = why;
        }
        dirty = true;
    }

    public boolean passed() {
        return !dirty;
    }

    /** Why the last purge failed ("" if it passed). */
    public String reason() {
        return reason;
    }
}
