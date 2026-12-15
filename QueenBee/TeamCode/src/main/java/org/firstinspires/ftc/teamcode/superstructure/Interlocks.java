package org.firstinspires.ftc.teamcode.superstructure;

/**
 * The one interlock table (ARCHITECTURE.md 10.4 plus the shovel v2 rows of M5-PLAN.md 5.3): every check returns the
 * {@link Refusal} that names it, or {@link Refusal#NONE}. The superstructure records the newest refusal per goal in
 * {@code SuperState.refusal} and raises the refusal rumble once per episode ({@link #episode}). Pure, allocation-free:
 * every method is a short boolean chain over the loop's facts in {@link Facts}.
 * <p>
 * Shovel rows [VERIFY SHOVEL-v2]: the deploy standoff, docked moves only DRAIN to INSERT, GATE never docked, the dock
 * gate (lateral and yaw), both corner pockets known empty for SEAT and DRAIN (G18), COLLECT needs STOW, DRAIN needs the
 * roller on first, the lift down whenever the shovel is out (CI-1), the lift moves only at STOW or GATE, the re-home
 * waits for STOW or GATE (G20), no feed with the shovel out (G21), the lob docks at STOW only, the pit switch.
 */
public final class Interlocks {
    /** The loop's facts the table reads (preallocated; {@link Superstructure} fills it). */
    public static final class Facts {
        public boolean zeroValid;
        public boolean liftDown;
        public boolean liftMoving;
        public ShovelPose shovelPose = ShovelPose.STOW;
        /** DOCK, SEAT, DRAIN, HOLD, or BACK_OFF. */
        public boolean docked;
        /** The FLOWER is at least the deploy standoff plus the sensor tolerance farther out than docked. */
        public boolean deployStandoff;
        /** The LT hold (TeleOp) or the webcam detector (AUTO) clears the sweep (G17). */
        public boolean sweepClear;
        /** Lateral offset and yaw inside the dock gate (F8). */
        public boolean dockAligned;
        public boolean pocketsEmpty;
        public boolean intakeForward;
        public int limitCount;
        public boolean s2Fault;
        public boolean gateFault;
        public boolean ehLost;
        public boolean disableShovel;
        public boolean disableTurret;
        public boolean disableLift;
        public boolean disableShooter;
        public boolean forcedPark;
        public boolean turretRangeLatched;
        public boolean liftRangeLatched;
        public boolean shovelRangeLatched;
    }

    private Refusal last = Refusal.NONE;

    /** Turret aim power and any shot need a valid zero, no range latch, no pit switch. */
    public Refusal turretAim(Facts f) {
        if (f.disableTurret) {
            return Refusal.PIT_DISABLED;
        }
        if (f.turretRangeLatched) {
            return Refusal.RANGE_LATCH;
        }
        if (!f.zeroValid) {
            return Refusal.ZERO_INVALID;
        }
        return Refusal.NONE;
    }

    /** A feed (one gate turn). */
    public Refusal feed(Facts f) {
        Refusal r = turretAim(f);
        if (r != Refusal.NONE) {
            return r;
        }
        if (f.disableShooter) {
            return Refusal.PIT_DISABLED;
        }
        if (f.shovelPose.isOut() || f.docked) {
            return Refusal.SHOT_SHOVEL_OUT;
        }
        if (f.liftMoving) {
            return Refusal.LIFT_MOVING;
        }
        if (f.gateFault) {
            return Refusal.GATE_FAULT;
        }
        if (f.ehLost) {
            return Refusal.EH_LOST;
        }
        return Refusal.NONE;
    }

    /** COLLECT: the mouth open (STOW, not docked), not full (G407). */
    public Refusal collect(Facts f, int cap) {
        if (f.limitCount >= cap) {
            return Refusal.COUNT_FULL;
        }
        if (f.shovelPose != ShovelPose.STOW || f.docked) {
            return Refusal.SHOVEL_MOUTH_CLOSED;
        }
        return Refusal.NONE;
    }

    /** The lift may move: the shovel at STOW or GATE, no latch, no pit switch. */
    public Refusal liftMove(Facts f) {
        if (f.disableLift) {
            return Refusal.PIT_DISABLED;
        }
        if (f.liftRangeLatched) {
            return Refusal.RANGE_LATCH;
        }
        if (!f.shovelPose.liftMayMove() || f.docked) {
            return Refusal.LIFT_SHOVEL_OUT;
        }
        return Refusal.NONE;
    }

    /** The turret re-home may start (G20). */
    public Refusal rehome(Facts f) {
        if (f.disableTurret) {
            return Refusal.PIT_DISABLED;
        }
        if (f.shovelPose.isOut() || f.docked) {
            return Refusal.REHOME_SHOVEL_OUT;
        }
        return Refusal.NONE;
    }

    /** Leave STOW or GATE for the sweep out (a FLOWER pull). */
    public Refusal sweepOut(Facts f) {
        if (f.disableShovel) {
            return Refusal.PIT_DISABLED;
        }
        if (f.shovelRangeLatched) {
            return Refusal.SHOVEL_FAULT;
        }
        if (f.forcedPark) {
            return Refusal.SHOVEL_FORCED_PARK;
        }
        if (f.s2Fault) {
            return Refusal.S2_FAULT;
        }
        if (f.limitCount > 0) {
            return Refusal.FLOWER_NOT_EMPTY;
        }
        if (!f.liftDown) {
            return Refusal.LIFT_NOT_DOWN;
        }
        if (!f.deployStandoff || !f.sweepClear) {
            return Refusal.SHOVEL_DEPLOY_STANDOFF;
        }
        return Refusal.NONE;
    }

    /** The sweep back in from INSERT (the standoff reached). */
    public Refusal sweepReturn(Facts f) {
        if (!f.deployStandoff) {
            return Refusal.SHOVEL_DEPLOY_STANDOFF;
        }
        return Refusal.NONE;
    }

    /** SEAT: aligned, both pockets known empty (G18). */
    public Refusal seat(Facts f) {
        if (!f.dockAligned) {
            return Refusal.SHOVEL_DOCK_GATE;
        }
        if (!f.pocketsEmpty) {
            return Refusal.SHOVEL_POCKET;
        }
        return Refusal.NONE;
    }

    /** DRAIN: seated, pockets known empty, the roller running forward first. */
    public Refusal drain(Facts f) {
        if (!f.pocketsEmpty) {
            return Refusal.SHOVEL_POCKET;
        }
        if (!f.intakeForward) {
            return Refusal.SHOVEL_ROLLER_OFF;
        }
        return Refusal.NONE;
    }

    /** A bail move while docked: only DRAIN to INSERT (and back within the drain); GATE never. */
    public Refusal dockedMove(Facts f, ShovelPose to) {
        if (!f.docked) {
            return Refusal.NONE;
        }
        if (to == ShovelPose.GATE) {
            return Refusal.SHOVEL_DOCK_GATE;
        }
        if (to == ShovelPose.INSERT || to == ShovelPose.DRAIN) {
            return Refusal.NONE;
        }
        return Refusal.SHOVEL_DOCKED_MOVE;
    }

    /** The FLOWER lob docks only with the shovel at STOW. */
    public Refusal lob(Facts f) {
        return f.shovelPose == ShovelPose.STOW && !f.docked ? Refusal.NONE : Refusal.LOB_SHOVEL_NOT_STOWED;
    }

    /**
     * True on the first loop of a refusal episode (a refusal different from last loop's), so the log line and the
     * rumble come once.
     */
    public boolean episode(Refusal r) {
        Refusal now = r == null ? Refusal.NONE : r;
        boolean first = now != Refusal.NONE && now != last;
        last = now;
        return first;
    }
}
