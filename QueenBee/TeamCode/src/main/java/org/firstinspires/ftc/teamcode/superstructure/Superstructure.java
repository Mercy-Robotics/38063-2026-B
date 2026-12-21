package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * The superstructure step (ARCHITECTURE.md 10 and 5.1 step 9; M5-PLAN.md 4.1): implements {@link SuperStep}. Each
 * loop, from safe defaults (step 9 already reset the outputs; every machine overrides only what its state names):
 * <ol>
 *   <li>the tunables (bound once per view, read each loop); {@link EhLossGuard} (stale, never data); the sensor
 *       passes (hood map, flywheel window, S1 and S2, S3, the shovel feedback);</li>
 *   <li>{@link DegradedModes} and {@link RuleGuards}: the goal from {@link Requests}, refused (named) when a device or a
 *       rule blocks it; a rule stop (G403, G404) stops every output;</li>
 *   <li>{@link TurretZero} (the INIT confirm in INIT only; the jump watch), {@link TurretRehome}, the four
 *       {@link JamWatch}es, the {@link RangeLatch}es, {@link S2Health};</li>
 *   <li>the machines: {@link IndexMachine}, {@link AimMachine}, {@link FireMachine} with its {@link GateCrank} and
 *       {@link Escapement}, {@link LiftMachine}, {@link ShovelMachine}; the {@link Interlocks} name each refusal;</li>
 *   <li>the two {@link ClearanceClamp} passes over the setpoints (clamp A the lift, then clamp B the turret, hood, and
 *       shovel against the lift's measured height and clamped command); then the setpoints go to {@link Mechanisms},
 *       and {@code state.sup} is published.</li>
 * </ol>
 * INIT moves nothing (user decision 16): {@link Mechanisms#enabled} is false until START. Every wait has a timeout
 * ({@code WaitsHaveTimeoutsTest}). The dock facts that TELEOP and AUTO own (at a FLOWER target, the range beyond the
 * dock, contact, alignment, the webcam checks) arrive in {@link #dock} each loop; until something fills them they
 * fail closed (no pull). Allocation-free per loop after the first.
 * <p>
 * M5 review fixes: a stop ask in {@link Requests} (a RULE or FAULT source: the TeleOp 0:00.3 cut, STOP) stops every
 * mechanism the same as a rule stop (G404); AUTO_SCORE's standing fire ask feeds under HOLD (and from a reached park
 * spot) without a SCORE ask, so the robot fires on its own (ARCHITECTURE.md 10.1); a shot counted by the wheel dip alone
 * leaves the queue on the next loop; the right corner pocket is EMPTY only from an INIT entry of 0 and UNKNOWN from the
 * first intake-forward loop after START (G18 fails closed); an unknown turret angle fails the hood and shovel clearance
 * checks closed; the four {@link JamWatch} results all act (the lift pauses at 0 power and refuses its goals on a fault,
 * the flywheel takes the burst and the overload cap), a jam fault stops only its own motor, and the driver's reverse hold
 * on that motor clears it.
 */
public final class Superstructure implements SuperStep {
    // ------------------------------------------------------------------------------------------- tunable helpers
    /** The slot of a tunable, or -1 when the view lacks it (the start value then stays; setup only). */
    public static int slot(TuningView v, String name) {
        return v == null ? -1 : v.slotOf(name, 0);
    }

    /** Slots for every name (setup only; allocates). */
    public static int[] slots(TuningView v, String[] names) {
        int[] s = new int[names.length];
        for (int i = 0; i < names.length; i++) {
            s[i] = slot(v, names[i]);
        }
        return s;
    }

    /** A {@code double} tunable, or {@code fallback} when unbound (allocation-free). */
    public static double read(TuningView v, int slot, double fallback) {
        if (v == null || slot < 0) {
            return fallback;
        }
        double d = v.getDouble(slot);
        return Double.isNaN(d) ? fallback : d;
    }

    /** An {@code int} tunable, or {@code fallback} when unbound. */
    public static int readInt(TuningView v, int slot, int fallback) {
        return v == null || slot < 0 ? fallback : v.getInt(slot);
    }

    /** A {@code boolean} tunable, or {@code fallback} when unbound. */
    public static boolean readBool(TuningView v, int slot, boolean fallback) {
        return v == null || slot < 0 ? fallback : v.getBoolean(slot);
    }

    // ------------------------------------------------------------------------------------------- the dock facts
    /** What TELEOP's {@code DockController} and the webcam know about the FLOWER this loop (fail closed). */
    public static final class DockFacts {
        public boolean atFlowerTarget;
        public double beyondDockM = Double.NaN;
        public boolean docked;
        public double lateralOffsetM = Double.NaN;
        public double yawErrRad = Double.NaN;
        public boolean flowerNectarSeen;
        public boolean opponentNectarOnColumn;
        public boolean webcamAbort;
        /** The forced park's drain fits before its start (AUTO-PLANNER.md 12.3). */
        public boolean drainFitsBeforePark;
        /** Balls in the FLOWER stack being touched (G407 transitive). */
        public int flowerStack;
        public boolean hiveFalling;
        public boolean nearHive;
    }

    /** The stall current of the goBILDA 5203 motors at 12 V (A; {@code QbTuning.Jam.STALL_12V_A}) [VERIFY]. */
    public static final double STALL_12V_A = QbTuning.Jam.STALL_12V_A;
    private static final double TURRET_CPR = QbConfig.Turret.COUNTS_PER_RAD;
    private static final double TURRET_RANGE_RAD = 3.543;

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
    public final JamWatch[] jams = new JamWatch[SuperState.JAM_COUNT];
    public final RangeLatch[] ranges = new RangeLatch[SuperState.MECH_COUNT];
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

    private TuningView boundView;
    private boolean bound;
    private double turretRangeRad = TURRET_RANGE_RAD;
    private double liftLatchLowM = -0.005;
    private double liftLatchHighM = 0.155;
    private double ejectMaxS = 5.0;
    private double scoreTimeoutS = 5.0;
    private double flowerUnlockMarginS = 1.0;
    private int[] slots;
    private static final String[] NAMES = {
            "Turret.RANGE_LATCH_RAD", "Lift.RANGE_LATCH_LOW_M", "Lift.RANGE_LATCH_HIGH_M", "Super.EJECT_MAX_S",
            "Super.SCORE_TIMEOUT_S", "Shot.FLOWER_UNLOCK_MARGIN_S"};

    private Goal lastGoal = Goal.IDLE;
    private double goalSinceS;
    private double lastIntakeCmd;
    private double lastIndexerCmd;
    private double lastLiftCmd;
    private double lastTurretCmd;
    private int lastHeld;
    private boolean wasStarted;
    private double wheelOverride = Double.NaN;
    /** A shot counted by the wheel dip alone last loop: the index machine removes the head this loop. */
    private boolean dipShotPending;
    /** This loop's stop: a rule stop (G403, G404 by the robot clock) or a stop ask in the requests. */
    private boolean stopAll;
    private double loopTS;

    public Superstructure(KineticPort port) {
        mech = new Mechanisms(port);
        shovel = new ShovelMachine(mech.shovel);
        jams[SuperState.JamMotor.INTAKE.ordinal()] = new JamWatch("Intake", STALL_12V_A);
        jams[SuperState.JamMotor.INDEXER.ordinal()] = new JamWatch("Indexer", STALL_12V_A);
        jams[SuperState.JamMotor.LIFT.ordinal()] = new JamWatch("Lift", STALL_12V_A);
        jams[SuperState.JamMotor.FLYWHEEL.ordinal()] = new JamWatch("Flywheel", STALL_12V_A);
        ranges[SuperState.Mech.LIFT.ordinal()] = new RangeLatch("Lift");
        ranges[SuperState.Mech.TURRET.ordinal()] = new RangeLatch("Turret");
        ranges[SuperState.Mech.HOOD.ordinal()] = new RangeLatch("Hood");
        ranges[SuperState.Mech.SHOVEL.ordinal()] = new RangeLatch("Shovel");
    }

    /** Looks every tunable slot up (once per view; setup or the first loop). */
    public void bind(TuningView v) {
        boundView = v;
        bound = true;
        slots = slots(v, NAMES);
        mech.bind(v);
        zero.bind(v);
        rehome.bind(v);
        index.bind(v);
        gate.bind(v);
        fire.bind(v);
        aim.bind(v);
        lift.bind(v);
        shovel.bind(v);
        s2.bind(v);
        degraded.bind(v);
        for (JamWatch j : jams) {
            j.bind(v);
        }
    }

    private void fill(TuningView v) {
        if (slots != null && v != null) {
            turretRangeRad = read(v, slots[0], turretRangeRad);
            liftLatchLowM = read(v, slots[1], liftLatchLowM);
            liftLatchHighM = read(v, slots[2], liftLatchHighM);
            ejectMaxS = read(v, slots[3], ejectMaxS);
            scoreTimeoutS = read(v, slots[4], scoreTimeoutS);
            flowerUnlockMarginS = read(v, slots[5], flowerUnlockMarginS);
        }
        mech.fill(v);
        zero.fill(v);
        rehome.fill(v);
        index.fill(v);
        gate.fill(v);
        fire.fill(v);
        aim.fill(v);
        lift.fill(v);
        shovel.fill(v);
        s2.fill(v);
        degraded.fill(v);
        for (int i = 0; i < jams.length; i++) {
            jams[i].fill(v);
        }
        rules.setFlowerUnlockMarginS(flowerUnlockMarginS);
    }

    /** A new OpMode (INIT): every machine at its start state. The turret zero carry is CORE's (the static hand-off). */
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
        for (int i = 0; i < jams.length; i++) {
            jams[i].resetForInit();
        }
        lastGoal = Goal.IDLE;
        goalSinceS = tS;
        wasStarted = false;
        dipShotPending = false;
        wheelOverride = Double.NaN;
    }

    // ------------------------------------------------------------------------------------------- step 9
    @Override
    public void update(Inputs in, RobotState state, Requests req, LoopContext ctx, Outputs out) {
        SuperState s = state.sup;
        s.clearEvents();
        clamp.beginLoop();
        TuningView v = state.tuning;
        if (!bound || v != boundView) {
            bind(v);
        }
        fill(v);
        double t = ctx.tS;
        double dt = ctx.dtCappedS > 0.0 ? ctx.dtCappedS : ctx.dtS;
        MatchInputs m = in.match;
        boolean started = m.phase == MatchInputs.Phase.RUNNING || (m.started && m.phase != MatchInputs.Phase.INIT);
        boolean init = m.phase == MatchInputs.Phase.INIT && !m.started;

        // ---- 1: the EH guard and the sensor passes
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
        mech.indexer.read(in.indexer, m.alliance, t, stale);
        mech.intake.read(in.intake);
        mech.shovel.read(in.shovel, dt);
        s.pocketLeft = pocketOf(mech.intake.pocket());
        if (init && req.countEntry >= 0) {
            // the right pocket has no sensor (G18, fails closed): only an INIT entry of 0 (or the AUTO hand-off) states
            // it empty, latched at START; any other entry leaves it unknown
            s.pocketRight = req.countEntry == 0 ? SuperState.Pocket.EMPTY : SuperState.Pocket.UNKNOWN;
        }
        if (started && (lastIntakeCmd > 0.0 || mech.indexer.s1PassStart())) {
            // the intake ran forward (or a ball passed S1): a ball may sit in the right pocket now
            s.pocketRight = SuperState.Pocket.UNKNOWN;
        }

        // ---- 2: devices and rules, the goal
        degraded.update(in, eh.lost());
        fillRules(in, state, m, t);
        rules.update(ruleArgs);
        // G404: the TeleOp cut at 0:00.3 (a RULE ask) and STOP stop every mechanism, not only the drive
        stopAll = rules.stopAll() || (started && req.stopAsked());
        loopTS = t;
        Goal g = req.goal();
        if (g == null) {
            g = Goal.IDLE;
        }
        s.refuse(g, Refusal.NONE); // the asked goal's refusal is this loop's (NONE when it runs)
        if (!degraded.allowed(g)) {
            s.refuse(g, degraded.why(g));
            g = degraded.allowed(Goal.HOLD) ? Goal.HOLD : Goal.IDLE;
        }
        if (stopAll) {
            g = Goal.IDLE;
        }
        if (g != lastGoal) {
            goalSinceS = t;
            lastGoal = g;
        }
        s.goal = g;
        s.mode = req.mode;

        // ---- 3: zero, re-home, jams, range latches
        long raw = in.turret.rawCounts;
        boolean rawValid = in.turret.connected;
        if (init && req.initConfirm && rawValid) {
            zero.confirmAtStop(raw);
            ranges[SuperState.Mech.TURRET.ordinal()].clearByInitConfirm();
            ranges[SuperState.Mech.LIFT.ordinal()].clearByInitConfirm();
            ranges[SuperState.Mech.HOOD.ordinal()].clearByInitConfirm();
            ranges[SuperState.Mech.SHOVEL.ordinal()].clearByInitConfirm();
            rehome.reset();
        }
        zero.update(raw, rawValid, in.turret.rawCountsPerS / TURRET_CPR, lastTurretCmd, dt);
        double turretNow = zero.valid() && rawValid ? zero.angleRad(raw) : Double.NaN;
        fillRehome(in, s, started, raw, rawValid, turretNow, t, dt);
        rehome.update(rehomeArgs);
        if (rehome.setNow()) {
            zero.setFromRehome(rehome.setRaw());
            ranges[SuperState.Mech.TURRET.ordinal()].clearByRehome();
            turretNow = zero.angleRad(raw);
        }
        if (rehome.event() == TurretRehome.Event.MISMATCH) {
            zero.invalidate();
            turretNow = Double.NaN;
        }
        publishZero(s);

        // the driver's reverse hold is the jam tool: it clears that motor's jam fault (M5 review fix)
        if (g == Goal.EJECT_ROLLER || g == Goal.GENTLE_REVERSE) {
            jams[SuperState.JamMotor.INTAKE.ordinal()].clearFaultByDriver();
        }
        if (g == Goal.EJECT_INDEXER || g == Goal.GENTLE_REVERSE) {
            jams[SuperState.JamMotor.INDEXER.ordinal()].clearFaultByDriver();
        }
        if (g == Goal.EJECT_FLYWHEEL) {
            jams[SuperState.JamMotor.FLYWHEEL.ordinal()].clearFaultByDriver();
        }
        updateJams(in, s, t, stale);
        // a burst pauses the lane; a fault stops only its own motor (fillIndex)
        boolean jamClearing = jams[SuperState.JamMotor.INTAKE.ordinal()].bursting()
                || jams[SuperState.JamMotor.INDEXER.ordinal()].bursting();

        boolean hoodValid = mech.shooter.hoodFeedbackValid();
        double liftNow = lift.zeroValid() && !stale && in.lift.connected ? lift.heightM() : Double.NaN;
        updateRanges(s, turretNow, liftNow, hoodValid);

        // ---- 4: the machines
        int limit = s.limitCount();
        boolean ehOk = !eh.lost();
        ShovelPose pose = shovel.pose();
        // facts for the interlocks: this loop's dock facts first (M5 review: never last loop's)
        fillDockArgs(req);
        fillFacts(s, pose, liftNow);
        facts.forcedPark = req.forcedParkActive();

        // index
        boolean collect = g == Goal.COLLECT && started && !rules.intakeOff();
        Refusal cr = collect ? interlocks.collect(facts, s2.cap(RuleGuards.MAX_CONTROL)) : Refusal.NONE;
        if (cr != Refusal.NONE) {
            // COUNT_FULL (G407), or the mouth not yet open: the shovel goes to STOW first
            s.refuse(Goal.COLLECT, cr);
            collect = false;
        }
        fillIndex(in, req, s, t, collect, jamClearing, g);
        index.update(indexArgs, s);
        s2.update(t, mech.indexer.s1PassStart(), mech.indexer.s2Rising(), mech.indexer.s2Blocked(),
                index.indexerPower() > 0.0, gate.state() != GateCrank.State.IDLE, fire.dipWithoutEdge());
        s.s2Fault = s2.faulted();

        // aim
        fillAim(state, req, s, g, t, turretNow, liftNow, hoodValid);
        aim.update(aimArgs);
        s.aim = aim.state();

        // fire
        fillFire(state, req, s, g, t, dt);
        fire.update(fireArgs, s);
        if (fire.firedByDipOnly()) {
            dipShotPending = true; // the index machine takes the head off next loop (it ran before the fire machine)
        }
        if (stopAll && fire.state() != SuperState.Fire.IDLE && fire.state() != SuperState.Fire.DONE
                && fire.state() != SuperState.Fire.ABORT) {
            fire.abort(t);
        }

        // lift
        fillLift(in, state, req, s, g, t, started, init, stale);
        lift.update(liftArgs, s);

        // shovel (its dock facts were filled before the interlock facts)
        fillShovel(req, s, g, t, started, liftNow, limit);
        shovel.update(shovelArgs);
        if (shovel.refusal() != Refusal.NONE) {
            s.refuse(Goal.FLOWER, shovel.refusal());
        }
        s.shovel = shovel.state();
        s.shovelPose = shovel.pose();

        // ---- 5: setpoints through the clamps
        mech.enabled = started && !stopAll && !degraded.fatal();
        // EH lost or stale: no shots (ARCHITECTURE.md 7.2); the gate is on the CH, so a turn in progress would still
        // push a ball into a wheel that is coasting down: halt it too
        if (!mech.enabled || mech.ehStale) {
            fire.gate.halt();
            if (fire.state() == SuperState.Fire.FEED_ONE || fire.state() == SuperState.Fire.RECOVER) {
                fire.abort(t); // a halted turn never finishes on its own: the window closes with it
            }
        }
        setTurret(state, s, turretNow, liftNow, hoodValid);
        double liftCmd = setLift(s, turretNow, liftNow, hoodValid);
        setHoodAndWheel(s, g, turretNow, liftNow, liftCmd, hoodValid);
        guardShovel(liftNow, liftCmd, turretNow, hoodValid);
        setRollers(req, s, g, t, ehOk);
        mech.turretZeroValid = zero.valid();
        mech.turretOffsetCounts = zero.offsetCounts();
        mech.liftZeroValid = lift.zeroValid();
        mech.liftZeroCounts = lift.zeroCounts();

        // ---- the feedback asks and the refusal episode
        publishFlags(s, g, limit);
        if (g == Goal.SCORE && !fire.feeding() && t - goalSinceS >= scoreTimeoutS - 1e-9
                && aim.state() != SuperState.Aim.READY) {
            s.refuse(Goal.SCORE, Refusal.WAIT_TIMEOUT);
        }
        wasStarted = started;
    }

    // ------------------------------------------------------------------------------------------- step 11
    @Override
    public void mechanisms(Inputs in, RobotState state, LoopContext ctx, Outputs out) {
        mech.run(in, ctx, out);
        if (mech.enabled && !mech.ehStale) {
            if (!Double.isNaN(wheelOverride)) {
                out.shooter.wheelPower = wheelOverride;
            } else {
                // the flywheel's watch: the reverse burst, the overload cap, 0 after its fault
                out.shooter.wheelPower = jams[SuperState.JamMotor.FLYWHEEL.ordinal()].apply(loopTS,
                        out.shooter.wheelPower);
            }
            JamWatch jl = jams[SuperState.JamMotor.LIFT.ordinal()];
            if (jl.bursting() || jl.faulted()) {
                // the lift's burst is a 0-power pause (gravity unloads it; no reverse drive into a stop), and 0 after
                // its fault (its goals are refused, fillLift)
                out.lift.power = 0.0;
            } else {
                double cap = jl.powerCap(loopTS);
                out.lift.power = Math.max(-cap, Math.min(cap, out.lift.power));
            }
        }
        lastIntakeCmd = out.intake.rollerPower;
        lastIndexerCmd = out.indexer.rollerPower;
        lastLiftCmd = out.lift.power;
        lastTurretCmd = out.turret.power;
    }

    // ------------------------------------------------------------------------------------------- pieces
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
        r.opponentNectarAboard = state.sup.index == SuperState.Index.REJECT;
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
        r.countsPerS = in.turret.rawCountsPerS;
        r.estAngleRad = Double.NaN;
        r.angleRad = turretNow;
        r.shotPending = fire.state() != SuperState.Fire.IDLE && fire.state() != SuperState.Fire.DONE
                || !gate.closed() || fire.feeding();
        // G20: STOW or GATE [VERIFY SHOVEL-v2]
        r.shovelSafe = (shovel.pose() == ShovelPose.STOW || shovel.pose() == ShovelPose.GATE) && !shovel.docked();
        r.liftInSweepBand = lift.zeroValid() && lift.down();
        r.g403 = rules.g403();
        r.afterEnd = rules.g404() && rules.stopAll();
        r.tagResidualRad = Double.NaN;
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
        JamWatch ji = jams[SuperState.JamMotor.INTAKE.ordinal()];
        ji.update(t, lastIntakeCmd, mech.intake.expectedSpeed(lastIntakeCmd), Math.abs(in.intake.rollerCountsPerS),
                in.intake.overCurrent, v, stale || !in.intake.connected, false);
        JamWatch jx = jams[SuperState.JamMotor.INDEXER.ordinal()];
        jx.update(t, lastIndexerCmd, mech.indexer.expectedSpeed(lastIndexerCmd),
                Math.abs(in.indexer.rollerCountsPerS), in.indexer.overCurrent, v, stale || !in.indexer.connected,
                false);
        JamWatch jl = jams[SuperState.JamMotor.LIFT.ordinal()];
        double liftFree = QbConfig.Lift.FREE_SPEED_MPS * QbConfig.Lift.COUNTS_PER_M;
        // a lift holding its height (or resting down) is not slow: E judges only a commanded move
        boolean liftMoving = lift.state() == SuperState.Lift.MOVING || lift.state() == SuperState.Lift.REZERO;
        jl.update(t, lastLiftCmd, liftMoving ? Math.abs(lastLiftCmd) * liftFree : 0.0,
                Math.abs(in.lift.rawCountsPerS), in.lift.overCurrent, v, stale || !in.lift.connected, false);
        JamWatch jf = jams[SuperState.JamMotor.FLYWHEEL.ordinal()];
        double target = mech.shooter.targetRadPerS();
        double wheel = mech.shooter.wheelRadPerS();
        jf.update(t, target > 0.0 ? 1.0 : 0.0, target * Shooter.MAIN_COUNTS_PER_RAD,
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
        if (w.clear() == JamWatch.Clear.REVERSE) {
            j.state = SuperState.JamState.REVERSE;
        }
        if (w.faulted()) {
            j.state = SuperState.JamState.FAULT;
        }
        j.tries = w.tries();
        j.disagreements = w.disagreements();
        j.encoderSuspect = w.encoderSuspect();
        j.sensorDisagree = w.disagreeRaised() || j.sensorDisagree;
        j.overcurrentStuck = w.event() == JamWatch.Event.OVERCURRENT_STUCK || j.overcurrentStuck;
    }

    private void updateRanges(SuperState s, double turretNow, double liftNow, boolean hoodValid) {
        RangeLatch rt = ranges[SuperState.Mech.TURRET.ordinal()];
        rt.update(turretNow, -turretRangeRad, turretRangeRad, zero.valid() && !Double.isNaN(turretNow));
        RangeLatch rl = ranges[SuperState.Mech.LIFT.ordinal()];
        rl.update(liftNow, liftLatchLowM, liftLatchHighM, !Double.isNaN(liftNow));
        RangeLatch rh = ranges[SuperState.Mech.HOOD.ordinal()];
        double hm = Math.toRadians(3.0); // the hood feedback band past its stops [TUNE]
        rh.update(mech.shooter.hoodRad(), Shooter.HOOD_LOW_RAD - hm, Shooter.HOOD_HIGH_RAD + hm, hoodValid);
        RangeLatch rs = ranges[SuperState.Mech.SHOVEL.ordinal()];
        double a = mech.shovel.alphaRad();
        double band = shovel.fbFaultBandRad;
        rs.update(a, shovel.insertAlphaRad - band, shovel.stowAlphaRad + band, mech.shovel.feedbackOk());
        for (int i = 0; i < ranges.length; i++) {
            s.rangeLatch[i] = ranges[i].latched();
        }
    }

    private void fillFacts(SuperState s, ShovelPose pose, double liftNow) {
        Interlocks.Facts f = facts;
        f.zeroValid = zero.valid();
        f.liftDown = lift.zeroValid() && lift.down();
        f.liftMoving = lift.state() == SuperState.Lift.MOVING || lift.state() == SuperState.Lift.REZERO;
        f.shovelPose = pose;
        f.docked = shovel.docked();
        f.deployStandoff = shovel.standoffOk(shovelArgs);
        f.sweepClear = shovelArgs.sweepClear;
        f.dockAligned = shovel.dockAligned(shovelArgs);
        f.pocketsEmpty = s.pocketLeft == SuperState.Pocket.EMPTY && s.pocketRight == SuperState.Pocket.EMPTY;
        f.intakeForward = index.intakePower() > 0.0;
        f.limitCount = s.limitCount();
        f.s2Fault = s.s2Fault;
        f.gateFault = s.gateFault;
        f.ehLost = eh.lost();
        f.disableShovel = degraded.disableShovel;
        f.disableTurret = degraded.disableTurret;
        f.disableLift = degraded.disableLift;
        f.disableShooter = degraded.disableShooter;
        f.forcedPark = false;
        f.turretRangeLatched = s.rangeLatch[SuperState.Mech.TURRET.ordinal()];
        f.liftRangeLatched = s.rangeLatch[SuperState.Mech.LIFT.ordinal()];
        f.shovelRangeLatched = s.rangeLatch[SuperState.Mech.SHOVEL.ordinal()];
    }

    private void fillIndex(Inputs in, Requests req, SuperState s, double t, boolean collect, boolean jamClearing,
                           Goal g) {
        IndexMachine.In x = indexArgs;
        x.tS = t;
        x.collect = collect;
        // a jam fault stops only its own motor: an intake fault leaves staging and feeding to the indexer
        x.intakeOk = !eh.stale() && in.intake.connected && !degraded.disableIntake
                && !jams[SuperState.JamMotor.INTAKE.ordinal()].faulted();
        x.indexerOk = !eh.stale() && in.indexer.connected && !degraded.disableIndexer
                && !jams[SuperState.JamMotor.INDEXER.ordinal()].faulted();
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
        x.feeding = fire.state() == SuperState.Fire.FEED_ONE;
        x.overCurrent = in.intake.overCurrent || in.indexer.overCurrent;
        x.reverseRoller = g == Goal.EJECT_ROLLER;
        x.gentleReverse = g == Goal.GENTLE_REVERSE;
        x.reverseIndexer = g == Goal.EJECT_INDEXER;
        x.jamClearing = jamClearing;
        // the INIT entry only (M5 review blocker 1): an entry re-sent after START would undo every counted ball
        x.countEntry = in.match.phase == MatchInputs.Phase.INIT && !in.match.started ? req.countEntry
                : Requests.NO_COUNT_ENTRY;
        x.countCap = s2.cap(RuleGuards.MAX_CONTROL);
        x.dipShot = dipShotPending;
        x.s2Fault = s.s2Fault;
        dipShotPending = false;
    }

    /**
     * AUTO_SCORE's standing fire ask (ARCHITECTURE.md, the SCORE goal row: "automatic in AUTO_SCORE"): under HOLD, or
     * at a reached park spot (PORT-MAP.md 6.6), the robot fires on its own when the fire gate passes. COLLECT, FLOWER,
     * the holds, and the stops keep their priority (no shot there).
     */
    private static boolean autoShot(Requests req, Goal g) {
        return req.fireAsked && req.fireMode == FireMode.AUTO_SCORE
                && (g == Goal.HOLD || (g == Goal.PARK && req.parkedAtSpot));
    }

    private void fillAim(RobotState state, Requests req, SuperState s, Goal g, double t, double turretNow,
                         double liftNow, boolean hoodValid) {
        AimMachine.In a = aimArgs;
        a.tS = t;
        a.zeroValid = zero.valid() && !s.rangeLatch[SuperState.Mech.TURRET.ordinal()];
        a.rehomeOwnsTurret = rehome.ownsTurret();
        a.held = s.limitCount() > 0;
        a.scoreAsked = g == Goal.SCORE || (g == Goal.MANUAL && req.fireAsked) || autoShot(req, g);
        a.preset = g == Goal.MANUAL || (req.fireMode != null && req.fireMode.isPreset());
        a.presetStep = req.presetStep;
        a.presetReset = req.presetReset;
        a.piece = s.queue.size() > 0 ? s.queue.type(0) : BallType.UNKNOWN;
        a.sol = state.shot;
        a.turretRad = turretNow;
        a.hoodRad = mech.shooter.hoodRad();
        a.hoodFeedbackValid = hoodValid;
        a.wheelRadPerS = mech.shooter.wheelRadPerS();
        a.liftM = liftNow;
        a.liftKnown = !Double.isNaN(liftNow);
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
                // name the rule that closed the gate (G403, G404, G409) before the generic fire gate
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
        l.shovelClear = r == Refusal.NONE && !fire.feeding();
        l.upHold = req.liftUpHold && g == Goal.MANUAL;
        l.robotSpeedMps = StrictMath.hypot(state.vxMPerS, state.vyMPerS);
        l.advisedM = aim.liftAdviceM();
        l.forceDown = g == Goal.FLOWER || req.forcedParkActive() || g == Goal.PARK;
        l.rezeroAsked = eh.rezeroLift();
        l.disabled = degraded.disableLift || s.rangeLatch[SuperState.Mech.LIFT.ordinal()]
                || jams[SuperState.JamMotor.LIFT.ordinal()].faulted();
        if (req.liftUpHold && r != Refusal.NONE) {
            s.refuse(Goal.MANUAL, r);
        }
    }

    private void fillShovel(Requests req, SuperState s, Goal g, double t, boolean started, double liftNow, int limit) {
        ShovelMachine.In x = shovelArgs;
        x.tS = t;
        x.started = started;
        x.pullAsked = g == Goal.FLOWER && req.shovel != Requests.ShovelAsk.NONE;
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
        x.flowerWindowOpen = !(rules.timeLeftS() <= RuleGuards.FLOWER_UNLOCK_LEFT_S + flowerUnlockMarginS
                && ruleArgs.teleop && ruleArgs.running);
        x.forcedPark = req.forcedParkActive();
        x.drainFitsBeforePark = dock.drainFitsBeforePark;
        x.disabled = degraded.disableShovel;
        x.liftDown = lift.zeroValid() && lift.down();
        x.s2Fault = s.s2Fault;
        x.intakeForward = index.intakePower() > 0.0;
        x.ballAtRoller = index.ballEntered();
        x.rollerJam = jams[SuperState.JamMotor.INTAKE.ordinal()].result() == JamWatch.Result.JAM;
        x.webcamAbort = dock.webcamAbort;
        // G407 transitive: touching the FLOWER keeps held plus the stack at 4 or fewer
        if (x.pullAsked && !RuleGuards.flowerTouchAllowed(limit, dock.flowerStack)) {
            x.pullAsked = false;
            s.refuse(Goal.FLOWER, Refusal.COUNT_FULL);
        }
        if (x.pullAsked && !RuleGuards.flowerPullAllowed(ruleArgs)) {
            x.pullAsked = false;
            s.refuse(Goal.FLOWER, Refusal.FLOWER_NECTAR_SEEN);
        }
    }

    /** This loop's dock facts into the shovel's inputs (before the interlock facts read them). */
    private void fillDockArgs(Requests req) {
        ShovelMachine.In x = shovelArgs;
        x.beyondDockM = dock.beyondDockM;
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
        if (r != Refusal.NONE || !aim.hasSetpoints() || Double.isNaN(turretNow)) {
            if (r != Refusal.NONE && aim.state() != SuperState.Aim.STOWED) {
                s.refuse(Goal.SCORE, r);
            }
            // no aim: hold where it is (no power without a valid zero)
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
            // psiDotFF is robot-relative (the bearing rate minus the yaw rate): hand the turret the field-lock pair
            double yaw = Double.isNaN(state.omegaRadPerS) ? 0.0 : state.omegaRadPerS;
            mech.turret.track(c, aim.turretRateRadPerS() + yaw, yaw);
        }
    }

    private double setLift(SuperState s, double turretNow, double liftNow, boolean hoodValid) {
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
            wheelOverride = -0.5; // the B hold: flywheel backward [est]
        } else if (aim.hasSetpoints() && !degraded.disableShooter
                && jams[SuperState.JamMotor.FLYWHEEL.ordinal()].clear() != JamWatch.Clear.FAULT) {
            mech.shooter.spin(aim.wheelCmdRadPerS(), aim.nectarBand());
        } else {
            mech.shooter.spin(0.0, false);
        }
        double hoodNow = hoodNowRad(hoodValid);
        if (aim.hasSetpoints() && !degraded.disableHood && !s.rangeLatch[SuperState.Mech.HOOD.ordinal()]) {
            // an unknown turret angle stays NaN: the clamp fails closed and the hood holds (ARCHITECTURE.md 10.5)
            double c = clamp.clampHood(aim.hoodCmdRad(), hoodNow, liftNow, liftCmd, turretNow, shovel.pose());
            if (!Double.isNaN(c)) {
                mech.shooter.hood(c);
            } else {
                mech.shooter.hood(Double.NaN);
            }
        } else {
            mech.shooter.stowHood();
        }
        s.hoodFeedbackValid = hoodValid;
        s.hoodRad = hoodValid ? mech.shooter.hoodRad() : 0.0;
        s.hoodRateRadPerS = hoodValid ? mech.shooter.hoodRateRadPerS() : 0.0;
    }

    /** The hood angle for the clamps: the feedback, else the last command (the servo is assumed there), else stow. */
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
        if (target == now && !now.isOut()) {
            return;
        }
        // an unknown turret angle stays NaN: the check fails closed (ARCHITECTURE.md 10.5)
        if (!clamp.shovelAllowed(target, now, liftNow, liftCmd, turretNow, hoodNowRad(hoodValid))) {
            // fails closed: nothing new is sent; the last pulse (or limp) stays
            mech.shovel.none();
        }
    }

    private void setRollers(Requests req, SuperState s, Goal g, double t, boolean ehOk) {
        double ip = index.intakePower();
        double xp = index.indexerPower();
        double gp = gate.power();
        double ov = gate.indexerOverride();
        if (!Double.isNaN(ov)) {
            xp = ov;
        }
        if (g.isEject() && t - goalSinceS >= ejectMaxS - 1e-9) {
            // every hold times out
            ip = 0.0;
            xp = 0.0;
            s.refuse(g, Refusal.WAIT_TIMEOUT);
        }
        if (rules.intakeOff() && ip > 0.0) {
            ip = 0.0;
        }
        ip = jams[SuperState.JamMotor.INTAKE.ordinal()].apply(t, ip);
        xp = jams[SuperState.JamMotor.INDEXER.ordinal()].apply(t, xp);
        mech.intakePower = ehOk ? ip : 0.0;
        mech.indexerPower = ehOk ? xp : 0.0;
        mech.gatePower = gp;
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
        for (int i = 0; i < s.rangeLatch.length; i++) {
            fault |= s.rangeLatch[i];
        }
        if (fault) {
            led |= SuperState.LED_FAULT;
        }
        s.ledFlags |= led;
        if (limit >= RuleGuards.MAX_CONTROL && lastHeld < RuleGuards.MAX_CONTROL) {
            s.rumbleFlags |= SuperState.RUMBLE_FULL;
        }
        lastHeld = limit;
        for (int i = 0; i < ranges.length; i++) {
            if (ranges[i].raisedThisLoop()) {
                s.rumbleFlags |= SuperState.RUMBLE_FAULT;
            }
        }
        if (s2.raisedThisLoop()) {
            s.rumbleFlags |= SuperState.RUMBLE_FAULT;
        }
    }
}
