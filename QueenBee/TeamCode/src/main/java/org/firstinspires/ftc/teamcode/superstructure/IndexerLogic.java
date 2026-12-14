package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.QbTuning.Indexer;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The indexer motor and the gate (one 5203 drives L1, L2, E, pinch C, and the kicker; the gate servo carries the two-finger
 * escapement). Jobs:
 * <ul>
 *   <li>Stage the head ball at P1 (S2 full) and hold it there.</li>
 *   <li>The jam rule: P1 empty for {@link Indexer#JAM_P1_EMPTY_SEC} with the indexer running and held of 1 or more is a JAM:
 *       {@link Indexer#UNJAM_CYCLES} reverse-then-forward cycles, count kept; if P1 still never fills, JAM_ALERT (purge check next).</li>
 *   <li>One gate cycle per fire request: open for {@link Indexer#GATE_OPEN_SEC}; the escapement holds ball 2; count S2
 *       full-to-empty edges and flywheel confirmation events for the window, then apply them to the {@link BallCounter}.</li>
 *   <li>Misfeed: P1 still full {@link Indexer#MISFEED_SEC} after the gate opened: close, reverse briefly, retry once; a second
 *       misfeed is a jam.</li>
 * </ul>
 * Pure Java. Call {@link #update} once per loop, then read {@link #indexerPower()} and {@link #gateOpen()}.
 */
@PortedFrom("skeleton:logic/indexer/IndexerLogic.java")
public final class IndexerLogic {
    public enum State {
        IDLE, STAGING, HOLD, GATE_OPEN, SHOT_WINDOW, MISFEED_REVERSE, JAM_REVERSE, JAM_FORWARD, JAM_ALERT, PURGE, MANUAL
    }

    /** What the intake wants from the indexer this loop. */
    public enum IntakeRequest {
        /** No request: the indexer stages on its own. */
        NONE,
        /** Run forward (intaking). */
        FORWARD,
        /** Hold still in brake (reverse pulse or reject: the 4th ball stays on S1). */
        HOLD
    }

    private final BallCounter counter;
    private State state = State.IDLE;
    private double stateStartSec;
    private double p1EmptySinceSec = Double.NaN;
    private int unjamCyclesDone;
    private int misfeeds;
    /** Set by {@link #requestShot()} for this loop only. */
    private boolean fireRequested;
    private boolean retryPending;
    /** The open jam alert came from a second misfeed (a ball stuck at P1), not from an empty P1. */
    private boolean alertFromMisfeed;
    private int windowEdges;
    private int windowEvents;
    private boolean lastShotNectar;
    private BallCounter.ShotResult lastShot;
    private boolean shotCompletedFlag;
    private double power;
    private boolean gate;

    public IndexerLogic(BallCounter counter) {
        this.counter = counter;
    }

    /** Ask for one shot (one gate cycle). Ignored unless the indexer is staged and idle. */
    public void requestShot() {
        fireRequested = true;
    }

    /** Starts the purge check (the caller makes sure the turret is on target and the flywheel at speed). */
    public void startPurge(double nowSec) {
        enter(State.PURGE, nowSec);
    }

    /** Clears an open jam alert (driver cleared it by hand). */
    public void clearJam(double nowSec) {
        unjamCyclesDone = 0;
        misfeeds = 0;
        alertFromMisfeed = false;
        enter(State.IDLE, nowSec);
    }

    /**
     * @param s2Staged       S2 beam broken: a ball at P1
     * @param s2FellThisLoop S2 full-to-empty edge this loop
     * @param dipThisLoop    a flywheel confirmation event started this loop
     * @param request        what the intake wants
     * @param manualPower    Y held: a manual power (non-zero overrides everything), else 0
     */
    public void update(boolean s2Staged, boolean s2FellThisLoop, boolean dipThisLoop, IntakeRequest request,
                       double manualPower, double nowSec) {
        shotCompletedFlag = false;
        if (manualPower != 0.0) {
            fireRequested = false;
            retryPending = false;
            if (state != State.MANUAL) {
                enter(State.MANUAL, nowSec);
            }
            power = manualPower;
            gate = false;
            return;
        } else if (state == State.MANUAL) {
            enter(State.IDLE, nowSec);
        }

        // Jam rule, in every state that runs the indexer forward: P1 empty for JAM_P1_EMPTY_SEC with held >= 1.
        boolean runningForward = state == State.STAGING || state == State.JAM_FORWARD;
        if (runningForward && !s2Staged && counter.held() >= 1) {
            if (Double.isNaN(p1EmptySinceSec)) {
                p1EmptySinceSec = nowSec;
            }
        } else {
            p1EmptySinceSec = Double.NaN;
        }

        switch (state) {
            case IDLE:
            case HOLD:
            case STAGING: {
                if (request == IntakeRequest.HOLD) {
                    setState(State.HOLD, nowSec);
                    power = 0.0;
                    gate = false;
                    break;
                }
                if ((fireRequested || retryPending) && s2Staged) {
                    retryPending = false;
                    windowEdges = 0;
                    windowEvents = 0;
                    enter(State.GATE_OPEN, nowSec);
                    power = Indexer.FORWARD_POWER;
                    gate = true;
                    break;
                }
                boolean wantStage = counter.held() >= 1 && !s2Staged;
                if (request == IntakeRequest.FORWARD || wantStage) {
                    setState(State.STAGING, nowSec);
                    power = Indexer.FORWARD_POWER;
                } else {
                    setState(s2Staged ? State.HOLD : State.IDLE, nowSec);
                    power = 0.0;
                }
                gate = false;
                if (state == State.STAGING && !Double.isNaN(p1EmptySinceSec)
                        && nowSec - p1EmptySinceSec >= Indexer.JAM_P1_EMPTY_SEC) {
                    unjamCyclesDone = 0;
                    enter(State.JAM_REVERSE, nowSec);
                    power = Indexer.REVERSE_POWER;
                }
                if (s2Staged) {
                    unjamCyclesDone = 0;
                }
                break;
            }
            case GATE_OPEN: {
                gate = true;
                power = Indexer.FORWARD_POWER;
                if (s2FellThisLoop) {
                    windowEdges++;
                }
                if (dipThisLoop) {
                    windowEvents++;
                }
                if (elapsed(nowSec) >= Indexer.MISFEED_SEC && s2Staged && windowEdges == 0) {
                    misfeed(nowSec);
                    break;
                }
                if (elapsed(nowSec) >= Indexer.GATE_OPEN_SEC) {
                    enter(State.SHOT_WINDOW, nowSec);
                    gate = false;
                    power = 0.0;
                }
                break;
            }
            case SHOT_WINDOW: {
                gate = false;
                power = 0.0;
                if (s2FellThisLoop) {
                    windowEdges++;
                }
                if (dipThisLoop) {
                    windowEvents++;
                }
                // Misfeed: P1 still full MISFEED_SEC after the gate opened and no ball left (the gate closes after
                // GATE_OPEN_SEC, so the check runs here too).
                if (windowEdges == 0 && s2Staged && elapsed(nowSec) + Indexer.GATE_OPEN_SEC >= Indexer.MISFEED_SEC) {
                    misfeed(nowSec);
                    break;
                }
                double window = Indexer.SHOT_WINDOW_SEC;
                if (windowEdges > windowEvents) {
                    window = Indexer.SHOT_WINDOW_LATE_SEC;  // wait for a late confirmation
                }
                if (elapsed(nowSec) + Indexer.GATE_OPEN_SEC >= window) {
                    BallCounter.ShotResult r = counter.applyShotWindow(windowEdges, windowEvents);
                    lastShot = r;
                    lastShotNectar = !r.types.isEmpty() && r.types.get(0).isNectar();
                    shotCompletedFlag = true;
                    if (r.popped > 0) {
                        misfeeds = 0;
                    }
                    enter(State.IDLE, nowSec);
                }
                break;
            }
            case MISFEED_REVERSE: {
                gate = false;
                power = Indexer.REVERSE_POWER;
                if (elapsed(nowSec) >= 0.1) {
                    enter(State.IDLE, nowSec);
                    retryPending = true;  // retry once
                    power = 0.0;
                }
                break;
            }
            case JAM_REVERSE: {
                gate = false;
                power = Indexer.REVERSE_POWER;
                if (elapsed(nowSec) >= Indexer.UNJAM_REVERSE_SEC) {
                    enter(State.JAM_FORWARD, nowSec);
                    power = Indexer.FORWARD_POWER;
                }
                break;
            }
            case JAM_FORWARD: {
                gate = false;
                power = Indexer.FORWARD_POWER;
                if (s2Staged) {
                    unjamCyclesDone = 0;
                    enter(State.HOLD, nowSec);
                    power = 0.0;
                } else if (elapsed(nowSec) >= Indexer.UNJAM_FORWARD_SEC) {
                    unjamCyclesDone++;
                    if (unjamCyclesDone >= Indexer.UNJAM_CYCLES) {
                        alertFromMisfeed = false;
                        enter(State.JAM_ALERT, nowSec);
                        power = 0.0;
                    } else {
                        enter(State.JAM_REVERSE, nowSec);
                        power = Indexer.REVERSE_POWER;
                    }
                }
                break;
            }
            case JAM_ALERT: {
                // The count stays high. The purge check (or the driver) clears it. An empty-P1 alert ends when P1 fills; a
                // misfeed alert (a ball stuck at P1) ends only when P1 empties (the driver cleared it, Y) or by clearJam, so the
                // gate does not keep cycling on a stuck ball.
                gate = false;
                power = 0.0;
                if (alertFromMisfeed ? !s2Staged : s2Staged) {
                    alertFromMisfeed = false;
                    enter(State.HOLD, nowSec);
                }
                break;
            }
            case PURGE: {
                gate = true;
                power = Indexer.FORWARD_POWER;
                if (s2FellThisLoop) {
                    windowEdges++;
                }
                if (elapsed(nowSec) >= Indexer.PURGE_SEC) {
                    gate = false;
                    power = 0.0;
                    enter(State.IDLE, nowSec);
                }
                break;
            }
            default:
                break;
        }
        fireRequested = false;
    }

    /** Misfeed: close, reverse briefly, retry once; a second misfeed is a jam (the alert stays open while P1 stays full). */
    private void misfeed(double nowSec) {
        misfeeds++;
        gate = false;
        if (misfeeds >= 2) {
            misfeeds = 0;
            alertFromMisfeed = true;
            enter(State.JAM_ALERT, nowSec);
            power = 0.0;
        } else {
            enter(State.MISFEED_REVERSE, nowSec);
            power = Indexer.REVERSE_POWER;
        }
    }

    /**
     * Finishes a purge check. The caller decides the pass: no S1 or S2 activity, no flywheel event, and intake and indexer currents
     * near their no-load baselines for the whole {@link Indexer#PURGE_SEC}.
     */
    public void finishPurge(boolean passed, double nowSec) {
        if (passed) {
            counter.purgePassed();
            unjamCyclesDone = 0;
            enter(State.IDLE, nowSec);
        } else {
            alertFromMisfeed = false;
            enter(State.JAM_ALERT, nowSec);
        }
    }

    private void setState(State s, double nowSec) {
        if (state != s) {
            enter(s, nowSec);
        }
    }

    private void enter(State s, double nowSec) {
        state = s;
        stateStartSec = nowSec;
    }

    private double elapsed(double nowSec) {
        return nowSec - stateStartSec;
    }

    public State state() {
        return state;
    }

    public double indexerPower() {
        return power;
    }

    public boolean gateOpen() {
        return gate;
    }

    /** True while a gate cycle or its window is open. */
    public boolean firing() {
        return state == State.GATE_OPEN || state == State.SHOT_WINDOW || state == State.MISFEED_REVERSE;
    }

    public boolean jammed() {
        return state == State.JAM_ALERT || state == State.JAM_REVERSE || state == State.JAM_FORWARD;
    }

    /** True for one loop after a gate window closed. */
    public boolean shotCompleted() {
        return shotCompletedFlag;
    }

    public BallCounter.ShotResult lastShot() {
        return lastShot;
    }

    /** True if the last fired ball was NECTAR (the flywheel then needs its recovery time). */
    public boolean lastShotNectar() {
        return lastShotNectar;
    }

    public boolean purging() {
        return state == State.PURGE;
    }

    /** S2 edges seen in the purge (any edge fails it: that ball is a shot). */
    public int purgeEdges() {
        return windowEdges;
    }
}
