package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DockController;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.shot.KickerFeed;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Steps 9 and 11: turns the goal into machine states and setpoints, passes the setpoints through the
 * {@link ClearanceClamp}, and hands them to {@link Mechanisms}. Nothing moves in INIT. Every wait has a timeout.
 * {@link #dock} fails closed until TeleOp or AUTO fills it (no pull). Allocation-free after the first loop.
 */
public final class Superstructure implements SuperStep {
    /** What the dock controller and the webcam know about the FLOWER this loop. */
    public static final class DockFacts {
        public boolean atFlowerTarget;
        public double beyondDockM = Double.NaN;
        public boolean docked;
        public double lateralOffsetM = Double.NaN;
        public double yawErrRad = Double.NaN;
        public boolean flowerNectarSeen;
        public boolean opponentNectarOnColumn;
        public boolean webcamAbort;
        /** The forced park's drain fits before its start. */
        public boolean drainFitsBeforePark;
        /** Balls in the FLOWER stack being touched; they count as held (G407). */
        public int flowerStack;
        public boolean hiveFalling;
        public boolean nearHive;
    }

    /** An indexer reverse that does not turn the motor ends after this long (s): a stall loads QB-IDX-03. MEASURE */
    public static final double INDEXER_REVERSE_STALL_S = 0.2;
    /** The next indexer reverse waits this long after three stalled ones in a row (s). */
    public static final double INDEXER_REVERSE_PAUSE_S = 2.0;
    private static final double TURRET_CPR = QbConfig.Turret.COUNTS_PER_RAD;
    private static final double TURRET_RANGE_RAD = 3.543;
    private static final double LIFT_RANGE_LOW_M = -0.005;
    private static final double LIFT_RANGE_HIGH_M = 0.155;
    /** The hood feedback may pass its stops by this much. */
    private static final double HOOD_RANGE_MARGIN_RAD = Math.toRadians(3.0);
    private static final double EJECT_MAX_S = 5.0;
    private static final double SCORE_TIMEOUT_S = 5.0;
    private static final double FLOWER_UNLOCK_MARGIN_S = 1.0;

    public final Mechanisms mech;
    public final TurretZero zero = new TurretZero();
    public final TurretRehome rehome = new TurretRehome();
    public final IndexMachine index = new IndexMachine();
    public final GateCrank gate = new GateCrank();
    public final Escapement escapement = new Escapement();
    public final FireMachine fire = new FireMachine(gate, escapement);
    public final AimMachine aim = new AimMachine();
    public final LiftMachine lift = new LiftMachine();
    public final ShovelMachine shovel;
    public final S2Health s2 = new S2Health();
    private final JamWatch intakeJam = new JamWatch();
    private final JamWatch indexerJam = new JamWatch();
    private final JamWatch liftJam = new JamWatch();
    private final JamWatch flywheelJam = new JamWatch();
    /** In the order of {@link SuperState.JamMotor}. */
    public final JamWatch[] jams = {intakeJam, indexerJam, liftJam, flywheelJam};
    private final RangeLatch liftRange = new RangeLatch();
    private final RangeLatch turretRange = new RangeLatch();
    private final RangeLatch hoodRange = new RangeLatch();
    private final RangeLatch shovelRange = new RangeLatch();
    /** In the order of {@link SuperState.Mech}. */
    public final RangeLatch[] ranges = {liftRange, turretRange, hoodRange, shovelRange};
    public final EhLossGuard eh = new EhLossGuard();
    public final DegradedModes degraded = new DegradedModes();
    public final RuleGuards rules = new RuleGuards();
    public final Interlocks interlocks = new Interlocks();
    public final ClearanceClamp clamp = new ClearanceClamp();
    public final DockFacts dock = new DockFacts();

    private final IndexMachine.In indexArgs = new IndexMachine.In();
    private final FireMachine.In fireArgs = new FireMachine.In();
    private final AimMachine.In aimArgs = new AimMachine.In();
    private final LiftMachine.In liftArgs = new LiftMachine.In();
    private final ShovelMachine.In shovelArgs = new ShovelMachine.In();
    private final TurretRehome.In rehomeArgs = new TurretRehome.In();
    private final RuleGuards.In ruleArgs = new RuleGuards.In();
    private final Interlocks.Facts facts = new Interlocks.Facts();

    private Goal lastGoal = Goal.IDLE;
    private double goalSinceS;
    private double lastIntakeCmd;
    /** The roller backward this long pushes a corner pocket ball out (s). MEASURE */
    static final double POCKET_REVERSE_S = 0.3;
    private double emptyReverseS;
    private double lastIndexerCmd;
    private double lastLiftCmd;
    private double lastTurretCmd;
    private int lastHeld;
    private double wheelOverride = Double.NaN;
    private final TurretZero.Carry carry = new TurretZero.Carry();
    private boolean carryTried;
    /** A shot counted by the wheel dip alone: the index machine removes the head next loop. */
    private boolean dipShotPending;
    /** A rule stop (G403, G404) or a stop ask. */
    private boolean stopAll;
    /** The clearance guard held the shovel back last loop. */
    private boolean shovelBlocked;
    private double loopTS;

    public Superstructure(KineticPort port) {
        mech = new Mechanisms(port);
        indexerJam.unjamMaxPower = 0.4;
        indexerJam.reverseStallS = INDEXER_REVERSE_STALL_S;
        indexerJam.reversePauseS = INDEXER_REVERSE_PAUSE_S;
        shovel = new ShovelMachine(mech.shovel);
        rules.setFlowerUnlockMarginS(FLOWER_UNLOCK_MARGIN_S);
    }

    private void fill(TuningView v) {
        mech.fill(v);
        index.fill(v);
        fire.fill(v);
        aim.fill(v);
        lift.fill(v);
        shovel.fill(v);
        degraded.fill(v);
    }

    /** INIT: every machine at its start state. */
    public void reset(RobotState state, double tS) {
        SuperState s = state.sup;
        s.clear();
        index.reset(s);
        escapement.reset();
        aim.reset();
        lift.reset();
        shovel.reset(tS);
        rehome.reset();
        s2.resetForInit();
        eh.reset();
        for (JamWatch j : jams) {
            j.resetForInit();
        }
        lastGoal = Goal.IDLE;
        goalSinceS = tS;
        dipShotPending = false;
        carryTried = false;
        shovelBlocked = false;
        wheelOverride = Double.NaN;
    }

    @Override
    public void update(Inputs in, RobotState state, Requests req, LoopContext ctx, Outputs out) {
        SuperState s = state.sup;
        s.clearEvents();
        clamp.beginLoop();
        fill(state.tuning);
        double t = ctx.tS;
        double dt = ctx.dtCappedS > 0.0 ? ctx.dtCappedS : ctx.dtS;
        MatchInputs m = in.match;
        boolean started = m.phase == MatchInputs.Phase.RUNNING || (m.started && m.phase != MatchInputs.Phase.INIT);
        boolean init = m.phase == MatchInputs.Phase.INIT && !m.started;

        eh.update(in.hub);
        boolean stale = eh.stale();
        s.ehLost = eh.lost();
        mech.ehStale = stale;
        mech.turret.ehLost(eh.lost());
        mech.lift.ehLost(eh.lost());
        if (eh.liftZeroLost()) {
            lift.invalidate();
        }
        mech.shooter.read(in.shooter, t, dt);
        mech.indexer.read(in.indexer, m.alliance, t);
        mech.intake.read(in.intake);
        mech.shovel.read(in.shovel, dt);
        s.pocketLeft = pocketOf(mech.intake.pocket());
        if (init && req.countEntry >= 0) {
            // the right pocket has no sensor: an INIT entry of 0 states it empty, and AUTO pre-loads go in the lane
            // a 0 that AUTO handed over is not the driver's statement: its right pocket may hold a ball
            boolean statedEmpty = req.countEntry == 0 && in.match.heldCount != 0;
            s.pocketRight = statedEmpty || in.match.opModeKind == MatchInputs.Kind.AUTO ? SuperState.Pocket.EMPTY : SuperState.Pocket.UNKNOWN;
        }
        if (started && !shovel.docked() && (lastIntakeCmd > 0.0 || mech.indexer.s1PassStart())) {
            // a ball may sit in the right pocket now; a pull's own drain feeds only the counted stack
            s.pocketRight = SuperState.Pocket.UNKNOWN;
        }
        if (started) {
            // four in the lane leave none for the pocket, and a reverse run empties it
            emptyReverseS = lastIntakeCmd < 0.0 && s.countKnown && s.heldCount == 0 ? emptyReverseS + dt : 0.0;
            if (s.countKnown && s.heldCount >= RuleGuards.MAX_CONTROL || emptyReverseS >= POCKET_REVERSE_S) {
                s.pocketRight = SuperState.Pocket.EMPTY;
            }
        }

        degraded.update(in, eh.lost());
        fillRules(in, state, m, t);
        rules.update(ruleArgs);
        // the 0:00.3 cut (a RULE ask) and STOP stop every mechanism, not only the drive (G404)
        stopAll = rules.stopAll() || (started && req.stopAsked());
        loopTS = t;
        Goal g = req.goal();
        if (g == null) {
            g = Goal.IDLE;
        }
        s.refuse(g, Refusal.NONE);
        if (!degraded.allowed(g)) {
            s.refuse(g, degraded.why(g));
            g = degraded.allowed(Goal.HOLD) ? Goal.HOLD : Goal.IDLE;
        }
        if (stopAll) {
            g = Goal.IDLE;
        }
        boolean pressed = g != lastGoal;
        if (pressed) {
            goalSinceS = t;
            lastGoal = g;
        }
        s.goal = g;
        s.mode = req.mode;

        long raw = in.turret.rawCounts;
        boolean rawValid = in.turret.connected;
        if (init && rawValid && !carryTried && m.turretCarryValid) {
            carryTried = true;
            carry.valid = true;
            carry.offsetCounts = m.turretCarryOffsetCounts;
            carry.lastRaw = m.turretCarryRaw;
            carry.writtenNs = m.turretCarryNs;
            zero.acceptHandoff(carry, raw, ctx.nowNs);
        }
        if (init && req.initConfirm && rawValid) {
            zero.confirmAtStop(raw);
            for (RangeLatch r : ranges) {
                r.clear();
            }
            rehome.reset();
        }
        zero.update(raw, rawValid, in.turret.rawCountsPerS / TURRET_CPR, lastTurretCmd, dt);
        double turretNow = zero.valid() && rawValid ? zero.angleRad(raw) : Double.NaN;
        fillRehome(in, s, started, raw, rawValid, turretNow, t, dt);
        rehome.update(rehomeArgs);
        if (rehome.setNow()) {
            zero.setFromRehome(rehome.setRaw());
            turretRange.clear();
            turretNow = zero.angleRad(raw);
        }
        if (rehome.event() == TurretRehome.Event.MISMATCH) {
            zero.invalidate();
            turretNow = Double.NaN;
        }
        publishZero(s);

        // the driver's reverse hold is the jam tool: it clears that motor's fault
        if (g == Goal.EJECT_ROLLER || g == Goal.GENTLE_REVERSE) {
            intakeJam.clearFaultByDriver(t);
        }
        if (pressed && (g == Goal.EJECT_INDEXER || g == Goal.GENTLE_REVERSE)) { // one try a press: a stall faults again
            indexerJam.clearFaultByDriver(t);
        }
        if (g == Goal.EJECT_FLYWHEEL) {
            flywheelJam.clearFaultByDriver(t);
        }
        updateJams(in, s, t, stale);
        // a burst pauses the lane; a fault stops only its own motor
        boolean jamClearing = intakeJam.bursting() || indexerJam.bursting();

        boolean hoodValid = mech.shooter.hoodFeedbackValid();
        double liftNow = lift.zeroValid() && !stale && in.lift.connected ? lift.heightM() : Double.NaN;
        updateRanges(s, turretNow, liftNow, hoodValid);

        int limit = s.limitCount();
        // this loop's dock facts, before the machines read them
        fillDockArgs(state, req);
        fillFacts(s);

        boolean collect = g == Goal.COLLECT && started && !rules.intakeOff();
        Refusal cr = collect ? interlocks.collect(facts, s2.cap(RuleGuards.MAX_CONTROL)) : Refusal.NONE;
        if (cr != Refusal.NONE) {
            // COUNT_FULL (G407), or the mouth is not open yet
            s.refuse(Goal.COLLECT, cr);
            collect = false;
        }
        // the pull's roller: up to speed from the dock on, until 4 are aboard
        boolean pulling = started && !rules.intakeOff() && (shovel.state() == SuperState.Shovel.SEAT
                || shovel.state() == SuperState.Shovel.DRAIN);
        // an unknown count acts as 4, so COLLECT is refused; it still runs the purge, which keeps the intake off (G407)
        boolean purgeAsked = cr == Refusal.COUNT_FULL && !s.countKnown;
        fillIndex(in, req, s, t, collect || pulling || purgeAsked, jamClearing, g);
        index.update(indexArgs, s);
        // only a lone ball must reach S2: one ahead of it may rest there with a hole on the beam
        s2.update(t, mech.indexer.s1PassStart() && s.heldCount <= 1, mech.indexer.s2Rising(),
                mech.indexer.s2Blocked(), index.indexerPower() > 0.0, gate.state() != GateCrank.State.IDLE,
                fire.dipWithoutEdge());
        s.s2Fault = s2.faulted();

        fillAim(state, req, s, g, t, turretNow, hoodValid);
        aim.update(aimArgs);
        s.aim = aim.state();

        fillFire(state, req, s, g, t, dt);
        fire.update(fireArgs, s);
        if (fire.dipWithoutEdge()) {
            dipShotPending = true; // the index machine already ran this loop
        }
        if (stopAll && fire.state() != SuperState.Fire.IDLE && fire.state() != SuperState.Fire.DONE
                && fire.state() != SuperState.Fire.ABORT) {
            fire.abort(t);
        }

        fillLift(in, state, req, s, g, t, started, init, stale);
        lift.update(liftArgs, s);

        fillShovel(req, s, g, t, started, limit);
        shovel.update(shovelArgs);
        if (shovel.refusal() != Refusal.NONE) {
            s.refuse(Goal.FLOWER, shovel.refusal());
        }
        s.shovel = shovel.state();
        s.shovelPose = shovel.pose();

        mech.enabled = started && !stopAll && !degraded.fatal();
        // the gate is on the Control Hub: without the Expansion Hub a turn would push a ball into a coasting wheel
        if (!mech.enabled || mech.ehStale) {
            fire.gate.halt();
            if (fire.state() == SuperState.Fire.FEED_ONE || fire.state() == SuperState.Fire.RECOVER) {
                fire.abort(t); // a halted turn never finishes on its own
            }
        }
        setTurret(state, s, turretNow, liftNow, hoodValid);
        double liftCmd = setLift(turretNow, liftNow, hoodValid);
        setHoodAndWheel(s, g, turretNow, liftNow, liftCmd, hoodValid);
        if (!shovelArgs.stopped) { // the guard's none() would cancel the freeze
            guardShovel(liftNow, liftCmd, turretNow, hoodValid);
        }
        setRollers(s, g, t);
        mech.turretZeroValid = zero.valid();
        mech.turretOffsetCounts = zero.offsetCounts();
        mech.liftZeroValid = lift.zeroValid();
        mech.liftZeroCounts = lift.zeroCounts();

        publishFlags(s, g, limit);
        if (g == Goal.SCORE && !fire.feeding() && t - goalSinceS >= SCORE_TIMEOUT_S - 1e-9
                && aim.state() != SuperState.Aim.READY) {
            s.refuse(Goal.SCORE, Refusal.WAIT_TIMEOUT);
        }
    }

    @Override
    public void mechanisms(Inputs in, RobotState state, LoopContext ctx, Outputs out) {
        mech.run(in, ctx, out);
        if (mech.enabled && !mech.ehStale) {
            if (!Double.isNaN(wheelOverride)) {
                out.shooter.wheelPower = wheelOverride;
            } else {
                // the reverse burst, the overload cap, or 0 after a fault
                out.shooter.wheelPower = flywheelJam.apply(loopTS, out.shooter.wheelPower);
            }
            if (liftJam.bursting() || liftJam.faulted()) {
                // the lift's burst is a pause at 0 power: gravity unloads it, and it never drives into a stop
                out.lift.power = 0.0;
            } else {
                double cap = liftJam.powerCap(loopTS);
                out.lift.power = Math.max(-cap, Math.min(cap, out.lift.power));
            }
        }
        lastIntakeCmd = out.intake.rollerPower;
        lastIndexerCmd = out.indexer.rollerPower;
        lastLiftCmd = out.lift.power;
        lastTurretCmd = out.turret.power;
    }

    private static SuperState.Pocket pocketOf(Intake.Pocket p) {
        switch (p) {
            case EMPTY:
                return SuperState.Pocket.EMPTY;
            case HELD:
                return SuperState.Pocket.HELD;
            default:
                return SuperState.Pocket.UNKNOWN;
        }
    }

    private void fillRules(Inputs in, RobotState state, MatchInputs m, double t) {
        RuleGuards.In r = ruleArgs;
        r.tS = t;
        r.auto = m.opModeKind == MatchInputs.Kind.AUTO;
        r.teleop = m.opModeKind == MatchInputs.Kind.TELEOP;
        r.running = m.phase == MatchInputs.Phase.RUNNING;
        r.stopped = m.phase == MatchInputs.Phase.STOPPED;
        r.alliance = m.alliance;
        r.poseValid = state.poseValid;
        r.xM = state.xM;
        r.yM = state.yM;
        r.headingRad = state.headingRad;
        r.vxMps = state.vxMPerS;
        r.vyMps = state.vyMPerS;
        r.held = state.sup.limitCount();
        r.flowerStack = dock.flowerStack;
        r.hiveFalling = dock.hiveFalling;
        r.nearHive = dock.nearHive;
        r.flowerNectarSeen = dock.flowerNectarSeen;
    }

    private void fillRehome(Inputs in, SuperState s, boolean started, long raw, boolean rawValid, double turretNow,
                            double t, double dt) {
        TurretRehome.In r = rehomeArgs;
        r.tS = t;
        r.dtS = dt;
        r.started = started;
        r.zeroValid = zero.valid();
        r.raw = raw;
        r.rawValid = rawValid;
        r.encoderDead = zero.encoderDead();
        r.countsPerS = in.turret.rawCountsPerS;
        r.angleRad = turretNow;
        r.shotPending = fire.state() != SuperState.Fire.IDLE && fire.state() != SuperState.Fire.DONE
                || !gate.closed() || fire.feeding();
        // VERIFY SHOVEL-v2
        r.shovelSafe = (shovel.pose() == ShovelPose.STOW || shovel.pose() == ShovelPose.GATE) && !shovel.docked();
        r.liftInSweepBand = lift.zeroValid() && lift.down();
        r.g403 = rules.g403();
        r.afterEnd = rules.g404() && rules.stopAll();
    }

    private void publishZero(SuperState s) {
        if (rehome.faulted()) {
            s.zero = SuperState.Zero.FAULT;
        } else if (zero.valid()) {
            s.zero = SuperState.Zero.VALID;
        } else {
            s.zero = zero.source() == TurretZero.Source.NONE && zero.event() == TurretZero.Event.NONE
                    && s.zero == SuperState.Zero.UNCONFIRMED ? SuperState.Zero.UNCONFIRMED : SuperState.Zero.INVALID;
        }
        s.rehome = rehome.state();
        s.rehomeTries = rehome.tries();
        s.turretZeroValid = zero.valid();
        s.turretZeroRad = -zero.offsetCounts() / TURRET_CPR;
    }

    private void updateJams(Inputs in, SuperState s, double t, boolean stale) {
        double v = in.hub.batteryV;
        intakeJam.update(t, lastIntakeCmd, mech.intake.expectedSpeed(lastIntakeCmd), Math.abs(in.intake.rollerCountsPerS),
                in.intake.overCurrent, v, stale || !in.intake.connected, false);
        indexerJam.update(t, lastIndexerCmd, mech.indexer.expectedSpeed(lastIndexerCmd),
                Math.abs(in.indexer.rollerCountsPerS), in.indexer.overCurrent, v, stale || !in.indexer.connected,
                false);
        double liftFree = QbConfig.Lift.FREE_SPEED_MPS * QbConfig.Lift.COUNTS_PER_M;
        // only a commanded move can be slow: holding or resting is not a jam
        boolean liftMoving = lift.state() == SuperState.Lift.MOVING || lift.state() == SuperState.Lift.REZERO;
        liftJam.update(t, lastLiftCmd, liftMoving ? Math.abs(lastLiftCmd) * liftFree : 0.0,
                Math.abs(in.lift.rawCountsPerS), in.lift.overCurrent, v, stale || !in.lift.connected, false);
        double target = mech.shooter.targetRadPerS();
        double wheel = mech.shooter.wheelRadPerS();
        flywheelJam.update(t, target > 0.0 ? 1.0 : 0.0, target * Shooter.MAIN_COUNTS_PER_RAD,
                Math.abs(in.shooter.wheelCountsPerS), in.shooter.wheelOverCurrent, v,
                stale || !in.shooter.connected, target > 0.0 && wheel < 0.9 * target);
        for (int i = 0; i < jams.length; i++) {
            copyJam(jams[i], s.jam[i]);
        }
    }

    private static void copyJam(JamWatch w, SuperState.Jam j) {
        switch (w.result()) {
            case SUSPECT_ENC:
                j.state = SuperState.JamState.SUSPECT_ENC;
                break;
            case SUSPECT_CUR:
                j.state = SuperState.JamState.SUSPECT_CUR;
                break;
            case JAM:
                j.state = SuperState.JamState.JAM;
                break;
            case OVERLOAD:
                j.state = SuperState.JamState.OVERLOAD;
                break;
            default:
                j.state = SuperState.JamState.NORMAL;
                break;
        }
        if (w.faulted()) {
            j.state = SuperState.JamState.FAULT;
        } else if (w.clear() == JamWatch.Clear.REVERSE) {
            j.state = SuperState.JamState.REVERSE;
        }
        j.tries = w.tries();
        j.disagreements = w.disagreements();
        j.encoderSuspect = w.encoderSuspect();
        j.sensorDisagree = w.disagreeRaised() || j.sensorDisagree;
        j.overcurrentStuck = w.event() == JamWatch.Event.OVERCURRENT_STUCK || j.overcurrentStuck;
    }

    private void updateRanges(SuperState s, double turretNow, double liftNow, boolean hoodValid) {
        turretRange.update(turretNow, -TURRET_RANGE_RAD, TURRET_RANGE_RAD, zero.valid() && !Double.isNaN(turretNow));
        liftRange.update(liftNow, LIFT_RANGE_LOW_M, LIFT_RANGE_HIGH_M, !Double.isNaN(liftNow));
        hoodRange.update(mech.shooter.hoodRad(), Shooter.HOOD_LOW_RAD - HOOD_RANGE_MARGIN_RAD,
                Shooter.HOOD_HIGH_RAD + HOOD_RANGE_MARGIN_RAD, hoodValid);
        double band = shovel.fbFaultBandRad;
        shovelRange.update(mech.shovel.alphaRad(), shovel.insertAlphaRad - band, shovel.stowAlphaRad + band,
                mech.shovel.feedbackOk());
        for (int i = 0; i < ranges.length; i++) {
            s.rangeLatch[i] = ranges[i].latched();
        }
    }

    private void fillFacts(SuperState s) {
        Interlocks.Facts f = facts;
        f.zeroValid = zero.valid();
        f.liftMoving = lift.state() == SuperState.Lift.MOVING || lift.state() == SuperState.Lift.REZERO;
        f.shovelPose = shovel.pose();
        f.docked = shovel.docked();
        f.shotsWithShovelOut = shovel.shotsWithShovelOut();
        f.limitCount = s.limitCount();
        f.gateFault = s.gateFault;
        f.ehLost = eh.lost();
        f.disableTurret = degraded.disableTurret;
        f.disableLift = degraded.disableLift;
        f.disableShooter = degraded.disableShooter;
        f.turretRangeLatched = turretRange.latched();
        f.liftRangeLatched = liftRange.latched();
    }

    private void fillIndex(Inputs in, Requests req, SuperState s, double t, boolean collect, boolean jamClearing,
                           Goal g) {
        IndexMachine.In x = indexArgs;
        x.tS = t;
        x.collect = collect;
        // a jam fault stops only its own motor
        x.intakeOk = !eh.stale() && in.intake.connected && !degraded.disableIntake
                && !intakeJam.faulted();
        x.indexerOk = !eh.stale() && in.indexer.connected && !degraded.disableIndexer
                && !indexerJam.faulted();
        x.s1PassStart = mech.indexer.s1PassStart();
        x.s1PassEnd = mech.indexer.s1PassEnd();
        x.s1Present = mech.indexer.s1Present();
        x.freshSample = mech.indexer.freshSampleThisLoop();
        x.sampleType = mech.indexer.lastSampleType();
        x.vote = mech.indexer.vote();
        x.s2Rising = mech.indexer.s2Rising();
        x.s2Falling = mech.indexer.s2Falling();
        x.s2Blocked = mech.indexer.s2Blocked();
        x.rollerTicks = eh.stale() ? Double.NaN : in.indexer.rollerCounts;
        x.intakeTicks = eh.stale() ? Double.NaN : in.intake.rollerCounts;
        x.feeding = fire.state() == SuperState.Fire.FEED_ONE;
        x.spinUp = req.fireAsked && !req.holdFire && (g == Goal.SCORE || g == Goal.MANUAL || autoShot(req, g))
                && aim.wheelCmdRadPerS() > 0.0 && mech.shooter.wheelRadPerS() > SPIN_UP_WHEEL * aim.wheelCmdRadPerS();
        x.overCurrent = in.intake.overCurrent || in.indexer.overCurrent;
        x.reverseRoller = g == Goal.EJECT_ROLLER;
        x.gentleReverse = g == Goal.GENTLE_REVERSE;
        x.reverseIndexer = g == Goal.EJECT_INDEXER;
        x.jamClearing = jamClearing;
        // INIT only: an entry sent again after START would undo every counted ball
        x.entryPollen = in.match.opModeKind == MatchInputs.Kind.AUTO;
        x.countEntry = in.match.phase == MatchInputs.Phase.INIT && !in.match.started ? req.countEntry
                : Requests.NO_COUNT_ENTRY;
        x.countCap = s2.cap(RuleGuards.MAX_CONTROL);
        x.dipShot = dipShotPending;
        x.s2Fault = s.s2Fault;
        dipShotPending = false;
    }

    /** AUTO_SCORE fires on its own under HOLD, or parked at the spot, when the fire gate passes. */
    private static boolean autoShot(Requests req, Goal g) {
        return req.fireAsked && req.fireMode == FireMode.AUTO_SCORE
                && (g == Goal.HOLD || (g == Goal.PARK && req.parkedAtSpot));
    }

    private void fillAim(RobotState state, Requests req, SuperState s, Goal g, double t, double turretNow,
                        boolean hoodValid) {
        AimMachine.In a = aimArgs;
        a.tS = t;
        a.zeroValid = zero.valid() && !turretRange.latched();
        a.rehomeOwnsTurret = rehome.ownsTurret();
        a.held = s.limitCount() > 0;
        a.scoreAsked = g == Goal.SCORE || (g == Goal.MANUAL && req.fireAsked) || autoShot(req, g);
        a.preset = g == Goal.MANUAL || (req.fireMode != null && req.fireMode.isPreset());
        a.presetStep = req.presetStep;
        a.presetReset = req.presetReset;
        a.piece = s.queue.size() > 0 ? s.queue.type(0) : BallType.UNKNOWN;
        a.sol = state.shot;
        a.ahead = state.shotAhead;
        a.stopping = req.aheadStop;
        a.feeding = s.feedWindowOpen;
        a.aheadTurnRad = req.ahead && req.aheadS <= PRE_AIM_S
                ? FieldFrames.wrapRad(req.aheadHeadingRad - state.headingRad) : Double.NaN;
        a.track = true;
        a.omegaRadPerS = state.omegaRadPerS;
        a.robotSpeedMps = StrictMath.hypot(state.vxMPerS, state.vyMPerS);
        a.turretRad = turretNow;
        a.hoodRad = mech.shooter.hoodRad();
        a.hoodFeedbackValid = hoodValid;
        a.wheelRadPerS = mech.shooter.wheelRadPerS();
    }

    private void fillFire(RobotState state, Requests req, SuperState s, Goal g, double t, double dt) {
        FireMachine.In f = fireArgs;
        f.tS = t;
        f.dtS = dt;
        boolean shotGoal = g == Goal.SCORE || g == Goal.MANUAL || autoShot(req, g);
        f.fireAsked = req.fireAsked && shotGoal && aim.ready();
        f.permit = state.fire.permit && !rules.noShot() && !rules.noGateTurn();
        f.holdFire = req.holdFire || req.fireHeld() || g.holdsFire;
        Refusal r = interlocks.feed(facts);
        f.shovelClear = shovel.clearForShots();
        f.gateOk = !s.gateFault && r != Refusal.GATE_FAULT;
        if (req.fireAsked && r != Refusal.NONE) {
            s.refuse(Goal.SCORE, r);
            if (interlocks.episode(r)) {
                s.rumbleFlags |= SuperState.RUMBLE_REFUSED;
            }
            f.fireAsked = false;
        }
        f.ballStaged = s.ballStaged;
        f.s2Fault = s.s2Fault;
        f.held = s.heldCount;
        f.countKnown = s.countKnown;
        f.headType = s.queue.size() > 0 ? s.queue.type(0) : BallType.UNKNOWN;
        f.s2Falling = mech.indexer.s2Falling();
        f.wheelRadPerS = mech.shooter.wheelRadPerS();
        f.wheelTargetRadPerS = aim.wheelCmdRadPerS();
        f.presetShot = req.fireMode != null && req.fireMode.isPreset();
        f.robotSpeedMps = StrictMath.hypot(state.vxMPerS, state.vyMPerS);
        f.yawRateRadPerS = state.omegaRadPerS;
        if (req.fireAsked && shotGoal) {
            Refusal w = fire.why(f);
            if (w == Refusal.FIRE_GATE) {
                // name the rule that closed the gate before the generic fire gate
                if (rules.g403()) {
                    w = Refusal.G403_TRANSITION;
                } else if (rules.g404()) {
                    w = Refusal.G404_END;
                } else if (rules.noShot()) {
                    w = Refusal.G409_HIVE_TIP;
                }
            }
            if (w != Refusal.NONE) {
                s.refuse(Goal.SCORE, w);
            }
        }
    }

    /** Raise for a volley when the solver scores the other height better than this. */
    public static double LIFT_GAIN = Double.parseDouble(System.getProperty("liftGain", "-9"));
    /**
     * The column's throw a POLLEN needs to reach the raised wheels, and a NECTAR's (m/s). 2.39 with no loss, 2.64 at the
     * middle guess, 3.21 at the worst. MEASURE
     */
    public double raisePollenMps = Double.parseDouble(System.getProperty("raiseMps", "2.64"));
    public double raiseNectarMps = raisePollenMps - 0.2;
    /** The rise and the settling (s) [est]. */
    static final double LIFT_LEAD_S = Double.parseDouble(System.getProperty("liftLead", "1.5"));
    private boolean liftUpChosen;
    /** The turret turns to the planned spot's shot this long before it gets there (s). */
    private static final double PRE_AIM_S = 1.0;
    private int volleyStartLaunches;

    /** The height is chosen before the first ball and kept until the volley ends. */
    private boolean autoLift(RobotState state, Requests req, SuperState s, Goal g, double batteryV) {
        // clearance rule CI-1: the lift stays down while the shovel is out
        boolean volley = g == Goal.SCORE && s.limitCount() > 0 && !req.liftLow && req.shovel == Requests.ShovelAsk.NONE;
        if (!volley || state.shot.nextCell) {
            volleyStartLaunches = s.launchCount; // the held balls are a new volley, at the other CELL
        }
        liftUpChosen = volley && (liftUpChosen || s.launchCount == volleyStartLaunches
                && (soon(state.shotAhead, req) || state.shot.feasible && state.shot.liftAdviceScore > LIFT_GAIN)
                && throwReaches(s, batteryV)
                && interlocks.liftMove(facts) == Refusal.NONE);
        return liftUpChosen;
    }

    /** The first ball, with every other one dragging on the rollers, still reaches the raised wheels. */
    private boolean throwReaches(SuperState s, double batteryV) {
        boolean nectar = s.queue.size() > 0 && s.queue.type(0).isNectar();
        return KickerFeed.throwMps(s.limitCount(), batteryV) >= (nectar ? raiseNectarMps : raisePollenMps); // false when NaN
    }

    /** The planned spot has a raised shot, and the robot is there in about the time the lift needs. */
    private static boolean soon(ShotSolution ahead, Requests req) {
        return req.ahead && ahead.feasible && req.aheadS <= LIFT_LEAD_S && ahead.liftAdviceScore != 0.0
                && ahead.liftAdviceScore > LIFT_GAIN;
    }

    private void fillLift(Inputs in, RobotState state, Requests req, SuperState s, Goal g, double t, boolean started,
                          boolean init, boolean stale) {
        LiftMachine.In l = liftArgs;
        l.tS = t;
        l.started = started;
        l.initConfirm = init && req.initConfirm;
        l.rawCounts = in.lift.rawCounts;
        l.countsPerS = in.lift.rawCountsPerS;
        l.fresh = !stale && in.lift.connected;
        Refusal r = interlocks.liftMove(facts);
        // a bail that fell waits for the lift zero, so the zero cannot wait for the bail: down is toward clearance
        boolean shovelWaits = r == Refusal.LIFT_SHOVEL_OUT && !lift.zeroValid() && shovelBlocked && !shovel.docked();
        l.shovelClear = (r == Refusal.NONE || shovelWaits) && !fire.feeding();
        l.upHold = req.liftUpHold && g == Goal.MANUAL || autoLift(state, req, s, g, in.hub.batteryV);
        l.robotSpeedMps = StrictMath.hypot(state.vxMPerS, state.vyMPerS);
        l.planned = req.ahead;
        l.forceDown = g == Goal.FLOWER || req.forcedParkActive() || g == Goal.PARK;
        l.rezeroAsked = eh.rezeroLift();
        l.disabled = degraded.disableLift || liftRange.latched() || liftJam.faulted();
        if (req.liftUpHold && r != Refusal.NONE) {
            s.refuse(Goal.MANUAL, r);
        }
    }

    private void fillShovel(Requests req, SuperState s, Goal g, double t, boolean started, int limit) {
        ShovelMachine.In x = shovelArgs;
        x.tS = t;
        x.started = started;
        boolean pullShots = g == Goal.SCORE && req.shovel == Requests.ShovelAsk.PULL_AND_SHOOT;
        x.readyAsked = req.shovel == Requests.ShovelAsk.READY;
        x.shotsAsked = pullShots || g == Goal.SCORE && x.readyAsked;
        x.pullAsked = pullShots || g == Goal.FLOWER && (req.shovel == Requests.ShovelAsk.FLOWER_PULL
                || req.shovel == Requests.ShovelAsk.MANUAL_HAND);
        x.collectAsked = g == Goal.COLLECT;
        x.reverseAsked = g == Goal.EJECT_ROLLER || g == Goal.GENTLE_REVERSE;
        x.held = limit;
        x.ballsAboard = limit > 0;
        x.opponentNectarAtMouth = s.index == SuperState.Index.REJECT;
        x.pocketBall = s.pocketLeft == SuperState.Pocket.HELD || s.pocketRight == SuperState.Pocket.HELD;
        x.pocketsKnownEmpty = s.pocketLeft == SuperState.Pocket.EMPTY && s.pocketRight == SuperState.Pocket.EMPTY;
        x.atFlowerTarget = dock.atFlowerTarget;
        x.flowerNectarSeen = dock.flowerNectarSeen;
        x.opponentNectarOnColumn = dock.opponentNectarOnColumn;
        x.flowerWindowOpen = !(rules.timeLeftS() <= RuleGuards.FLOWER_UNLOCK_LEFT_S + FLOWER_UNLOCK_MARGIN_S
                && ruleArgs.teleop && ruleArgs.running);
        x.forcedPark = req.forcedParkActive();
        x.drainFitsBeforePark = dock.drainFitsBeforePark;
        x.disabled = degraded.disableShovel;
        x.stopped = stopAll || degraded.fatal();
        x.blocked = shovelBlocked;
        x.liftDown = lift.zeroValid() && lift.down();
        x.s2Fault = s.s2Fault;
        x.intakeForward = index.intakePower() > 0.0;
        x.ballAtRoller = index.ballEntered();
        x.rollerJam = intakeJam.result() == JamWatch.Result.JAM;
        x.webcamAbort = dock.webcamAbort;
        // touching the FLOWER keeps held plus its stack at 4 or fewer (G407)
        if (x.pullAsked && !RuleGuards.flowerTouchAllowed(limit, dock.flowerStack)) {
            x.pullAsked = false;
            s.refuse(Goal.FLOWER, Refusal.COUNT_FULL);
        }
        if (x.pullAsked && !RuleGuards.flowerPullAllowed(ruleArgs)) {
            x.pullAsked = false;
            s.refuse(Goal.FLOWER, Refusal.FLOWER_NECTAR_SEEN);
        }
    }

    private void fillDockArgs(RobotState state, Requests req) {
        ShovelMachine.In x = shovelArgs;
        x.beyondDockM = dock.beyondDockM;
        if (Double.isNaN(x.beyondDockM) && state.poseValid && (shovel.docked()
                || shovel.state() == SuperState.Shovel.SWEEP_OUT || req.shovel == Requests.ShovelAsk.READY)) {
            // no dock drive, and the shovel is out or about to be: the pose says when it may swing
            x.beyondDockM = StaticKeepOuts.nearestFlowerM(state.xM, state.yM) - DockController.ESTIMATE_DEPTH_M;
        }
        x.sweepClear = req.sweepClearByDriver;
        x.docked = dock.docked;
        x.lateralOffsetM = dock.lateralOffsetM;
        x.yawErrRad = dock.yawErrRad;
    }

    private void setTurret(RobotState state, SuperState s, double turretNow, double liftNow, boolean hoodValid) {
        if (rehome.ownsTurret()) {
            mech.turret.power(rehome.power());
            return;
        }
        Refusal r = interlocks.turretAim(facts);
        if (r != Refusal.NONE || !aim.hasTurretSetpoint() || Double.isNaN(turretNow)) {
            if (r != Refusal.NONE && aim.state() != SuperState.Aim.STOWED) {
                s.refuse(Goal.SCORE, r);
            }
            // no aim: hold here, or no power without a valid zero
            if (zero.valid() && !Double.isNaN(turretNow) && r == Refusal.NONE) {
                mech.turret.hold(turretNow);
            } else {
                mech.turret.off();
            }
            return;
        }
        double hoodNow = hoodNowRad(hoodValid);
        double c = clamp.clampTurret(aim.turretCmdRad(), turretNow, liftNow, Double.NaN, hoodNow, shovel.pose());
        if (Double.isNaN(c)) {
            mech.turret.hold(turretNow);
        } else {
            // the turret rate is robot-relative: give the turret the field-lock pair
            double yaw = Double.isNaN(state.omegaRadPerS) ? 0.0 : state.omegaRadPerS;
            mech.turret.track(c, aim.turretRateRadPerS() + yaw, yaw);
        }
    }

    private double setLift(double turretNow, double liftNow, boolean hoodValid) {
        switch (lift.drive()) {
            case POWER:
                mech.lift.power(lift.power());
                return liftNow;
            case POSITION:
                double c = clamp.clampLift(lift.goalM(), liftNow, turretNow, hoodNowRad(hoodValid), shovel.pose(),
                        shovel.targetPose());
                if (Double.isNaN(c)) {
                    mech.lift.off();
                    return liftNow;
                }
                mech.lift.goTo(c);
                return c;
            default:
                mech.lift.off();
                return liftNow;
        }
    }

    private void setHoodAndWheel(SuperState s, Goal g, double turretNow, double liftNow, double liftCmd,
                                 boolean hoodValid) {
        wheelOverride = Double.NaN;
        if (g == Goal.EJECT_FLYWHEEL) {
            mech.shooter.spin(0.0, false);
            wheelOverride = -0.5; // the B hold
        } else if (aim.hasShooterSetpoints() && !degraded.disableShooter && flywheelJam.clear() != JamWatch.Clear.FAULT) {
            mech.shooter.spin(aim.wheelCmdRadPerS(), aim.nectarBand());
        } else {
            mech.shooter.spin(0.0, false);
        }
        double hoodNow = hoodNowRad(hoodValid);
        if (aim.hasShooterSetpoints() && !degraded.disableHood && !hoodRange.latched()) {
            // an unknown turret angle stays NaN: the clamp fails closed and the hood holds
            mech.shooter.hood(clamp.clampHood(aim.hoodCmdRad(), hoodNow, liftNow, liftCmd, turretNow, shovel.pose()));
        } else {
            mech.shooter.stowHood();
        }
        s.hoodFeedbackValid = hoodValid;
        s.hoodRad = hoodValid ? mech.shooter.hoodRad() : 0.0;
        s.hoodRateRadPerS = hoodValid ? mech.shooter.hoodRateRadPerS() : 0.0;
    }

    /** The hood angle for the clamps: the feedback, else the last command, else stow. */
    private double hoodNowRad(boolean hoodValid) {
        if (hoodValid) {
            return mech.shooter.hoodRad();
        }
        double c = mech.shooter.hoodCommandRad();
        return Double.isNaN(c) ? Shooter.HOOD_HIGH_RAD : c;
    }

    private void guardShovel(double liftNow, double liftCmd, double turretNow, boolean hoodValid) {
        ShovelPose target = shovel.targetPose();
        ShovelPose now = shovel.pose();
        shovelBlocked = false;
        if (target == now && !now.isOut()) {
            return;
        }
        double hoodNow = hoodNowRad(hoodValid);
        // a lost turret zero must not strand a bail that is out: the re-home and the park wait for it
        boolean clear = Double.isNaN(turretNow)
                ? clamp.shovelAllowedAtEveryTurret(target, now, liftNow, liftCmd, hoodNow)
                : clamp.shovelAllowed(target, now, liftNow, liftCmd, turretNow, hoodNow);
        if (!clear) {
            // send nothing new; the last pulse (or limp) stays
            mech.shovel.none();
            shovelBlocked = true;
        }
    }

    /** The indexer spins up against the gate once the wheel has this share of its speed: it needs 0.3 s, the wheel more. */
    private static final double SPIN_UP_WHEEL = 0.9;
    /** A stalled indexer motor can crack QB-IDX-03 above these powers. */
    static final double INDEXER_MAX_FORWARD = 0.8333; // 10 V of 12
    static final double INDEXER_MAX_REVERSE = 0.35;

    private void setRollers(SuperState s, Goal g, double t) {
        double ip = index.intakePower();
        double xp = index.indexerPower();
        double ov = gate.indexerOverride();
        if (!Double.isNaN(ov) && indexArgs.indexerOk) {
            xp = ov;
        }
        if (g.isEject() && t - goalSinceS >= EJECT_MAX_S - 1e-9) {
            // every hold times out
            ip = 0.0;
            xp = 0.0;
            s.refuse(g, Refusal.WAIT_TIMEOUT);
        }
        if (rules.intakeOff() && ip > 0.0) {
            ip = 0.0;
        }
        ip = intakeJam.apply(t, ip);
        xp = indexerJam.apply(t, xp);
        mech.intakePower = eh.lost() ? 0.0 : ip;
        mech.indexerPower = eh.lost() ? 0.0 : Math.max(-INDEXER_MAX_REVERSE, Math.min(INDEXER_MAX_FORWARD, xp));
        mech.gatePower = gate.power();
        mech.escapementRad = escapement.commandRad();
    }

    private void publishFlags(SuperState s, Goal g, int limit) {
        int led = 0;
        if (s.ehLost) {
            led |= SuperState.LED_EH_LOST;
        }
        if (!zero.valid()) {
            led |= SuperState.LED_ZERO_INVALID;
        }
        if (fire.feeding()) {
            led |= SuperState.LED_FIRING;
        }
        if (aim.ready()) {
            led |= SuperState.LED_SHOT_READY;
        }
        if (shovel.docked()) {
            led |= SuperState.LED_FLOWER;
        }
        if (s.index == SuperState.Index.COLLECTING) {
            led |= SuperState.LED_COLLECTING;
        }
        boolean fault = s.gateFault || s.s2Fault || shovel.faulted() || rehome.faulted();
        for (boolean latched : s.rangeLatch) {
            fault |= latched;
        }
        if (fault) {
            led |= SuperState.LED_FAULT;
        }
        s.ledFlags |= led;
        if (limit >= RuleGuards.MAX_CONTROL && lastHeld < RuleGuards.MAX_CONTROL) {
            s.rumbleFlags |= SuperState.RUMBLE_FULL;
        }
        lastHeld = limit;
        boolean raised = s2.raisedThisLoop();
        for (RangeLatch r : ranges) {
            raised |= r.raisedThisLoop();
        }
        if (raised) {
            s.rumbleFlags |= SuperState.RUMBLE_FAULT;
        }
    }
}
