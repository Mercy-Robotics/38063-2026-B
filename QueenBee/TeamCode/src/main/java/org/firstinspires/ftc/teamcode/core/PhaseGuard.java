package org.firstinspires.ftc.teamcode.core;

/**
 * Wraps each of the 17 loop steps (ARCHITECTURE.md 5.1, 7.2): an exception in a step never leaves the loop. The step's
 * subsystem drops to its safe output ({@link #safeFor}), the fault is counted, and the first fault of a step logs one
 * line through one alert ({@code PHASE_<STEP>}, ERROR). A drive-step exception switches the drive to sticks-only
 * ({@code drive/SticksDrive}, the StarterBot's LEGACY loop guard) for the rest of the OpMode.
 * <p>
 * The caller ({@code Robot}) applies the safe action; this class decides and records. It also keeps the order of the
 * steps run this loop for {@code UpdateOrderTest}. Allocation-free on the normal path; a fault keeps the exception's
 * text once.
 * <p>
 * A {@link VirtualMachineError} (out of memory, stack overflow) or a {@link ThreadDeath} is not a step fault: it is
 * rethrown, so the loop never keeps running in a broken JVM. The SDK's {@code terminateOpModeNow()} throws its
 * {@code ForceStopException} to end the OpMode; that is rethrown too (matched by simple name: pure core cannot import
 * the SDK type). Review R15.
 */
public final class PhaseGuard {
    /** What the caller does when a step throws. */
    public enum SafeAction {
        /** CLOCK: the capped {@code dt} is 0 for this loop (nothing integrates over an unknown time). */
        ZERO_DT,
        /** BULK_CLEAR, READ, INTENT: every output safe for this loop (zero drive, mechanisms safe). */
        SAFE_ALL,
        /** RECORD_INPUTS, RECORD_OUTPUTS: the input recorder is off for the rest of the OpMode. */
        LOGGING_OFF,
        /** FUSION: the pose holds its last value and is marked not trusted. */
        POSE_HOLD,
        /** GAME_MODEL, SHOT, SUPERSTRUCTURE, MECHANISMS, WORKER_POST: every mechanism output safe for this loop. */
        SAFE_MECHANISMS,
        /** DRIVE: zero drive this loop, then sticks-only for the rest of the OpMode. */
        STICKS_ONLY,
        /** WRITE: the rest of this loop's writes are skipped; the next loop writes again. */
        SKIP_WRITES,
        /** PUBLISH: publishing is off for the rest of the OpMode. */
        PUBLISH_OFF,
        /** KINETIC_LOOP: Kinetic calls stop for the rest of the OpMode. */
        KINETIC_OFF,
        /** LOOP_TIMER: loop timing is off for the rest of the OpMode. */
        TIMER_OFF
    }

    private static final LoopSection[] SECTIONS = LoopSection.values();

    private final Alerts alerts;
    private final int[] alertId = new int[SECTIONS.length];
    private final long[] faults = new long[SECTIONS.length];
    private final boolean[] logged = new boolean[SECTIONS.length];
    private boolean sticksOnly;
    private LoopSection current;
    private LoopSection lastFault;
    private final LoopSection[] order = new LoopSection[SECTIONS.length * 2];
    private int orderCount;

    public PhaseGuard(Alerts alerts) {
        this.alerts = alerts;
        for (LoopSection s : SECTIONS) {
            alertId[s.ordinal()] = alerts.register("PHASE_" + s.name(), Alerts.Level.ERROR);
        }
    }

    /** The safe action for a step (fixed by the design, the same in every world). */
    public static SafeAction safeFor(LoopSection s) {
        switch (s) {
            case CLOCK:
                return SafeAction.ZERO_DT;
            case BULK_CLEAR:
            case READ:
            case INTENT:
                return SafeAction.SAFE_ALL;
            case RECORD_INPUTS:
            case RECORD_OUTPUTS:
                return SafeAction.LOGGING_OFF;
            case FUSION:
                return SafeAction.POSE_HOLD;
            case DRIVE:
                return SafeAction.STICKS_ONLY;
            case WRITE:
                return SafeAction.SKIP_WRITES;
            case PUBLISH:
                return SafeAction.PUBLISH_OFF;
            case KINETIC_LOOP:
                return SafeAction.KINETIC_OFF;
            case LOOP_TIMER:
                return SafeAction.TIMER_OFF;
            default:
                return SafeAction.SAFE_MECHANISMS;
        }
    }

    /** Simple name of the SDK's {@code OpModeManagerImpl.ForceStopException}, rethrown as the OpMode's end. */
    static final String FORCE_STOP = "ForceStopException";

    /** Starts a loop's step-order record. */
    public void beginLoop() {
        orderCount = 0;
        current = null;
    }

    /**
     * Runs one step. Returns true when it finished; false when it threw (the fault is recorded; the caller applies
     * {@link #safeFor}).
     */
    public boolean run(LoopSection s, Runnable step) {
        // (FORCE_STOP: matched by name, so core keeps no SDK import.)
        current = s;
        if (orderCount < order.length) {
            order[orderCount++] = s;
        }
        try {
            step.run();
            return true;
        } catch (VirtualMachineError | ThreadDeath fatal) {
            throw fatal;
        } catch (Throwable t) {
            if (t instanceof RuntimeException && FORCE_STOP.equals(t.getClass().getSimpleName())) {
                throw (RuntimeException) t; // the SDK ending the OpMode (terminateOpModeNow): not a step fault
            }
            fault(s, t);
            return false;
        } finally {
            current = null;
        }
    }

    /** Records a fault of a step (also used when a caller catches one itself). */
    public void fault(LoopSection s, Throwable t) {
        int i = s.ordinal();
        faults[i]++;
        lastFault = s;
        if (!logged[i]) {
            logged[i] = true;
            alerts.raise(alertId[i], t == null ? s.name() : t.toString());
        }
        if (safeFor(s) == SafeAction.STICKS_ONLY) {
            sticksOnly = true;
        }
    }

    /** A new OpMode: sticks-only and the once-per-step log reset. */
    public void resetOpMode() {
        sticksOnly = false;
        lastFault = null;
        for (int i = 0; i < faults.length; i++) {
            faults[i] = 0;
            logged[i] = false;
        }
    }

    /** True once a drive step threw in this OpMode. */
    public boolean sticksOnly() {
        return sticksOnly;
    }

    /** The step running now, or null between steps. */
    public LoopSection current() {
        return current;
    }

    public long faults(LoopSection s) {
        return faults[s.ordinal()];
    }

    public LoopSection lastFault() {
        return lastFault;
    }

    /** The alert id of a step's fault alert. */
    public int alertId(LoopSection s) {
        return alertId[s.ordinal()];
    }

    /** Steps run this loop, in order. */
    public int orderCount() {
        return orderCount;
    }

    public LoopSection orderAt(int i) {
        return order[i];
    }
}
