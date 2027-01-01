package org.firstinspires.ftc.teamcode.sim.world;

import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.sim.FieldBlockers;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;

/**
 * The sim arena: other robots and their policies, and the contact between our robot, the agents, the walls, the HIVE base,
 * the FLOWER pipes, and the balls ({@link BallContacts}). {@code SimWorld} steps it after the plants and the ball world.
 * <p>
 * Our chassis gets its velocity change and overlap correction through {@link SimChassis#addContact} on the drive plant's
 * next step, so the Pinpoint and the IMU see a push. HIVE contact (G417), rams (G420), and PINs (G421) go to the referee.
 * <p>
 * Deterministic: its one random stream is seeded from {@code SimWorld.arenaSeed}. A step allocates nothing. Match time is
 * the sim time minus {@link #matchStartS}.
 */
public final class Arena implements SimArena {
    /** A partner, two opponents, and a spare. */
    public static final int MAX_AGENTS = 4;
    private static final double AUTO_S = 30.0;
    private static final double TRANSITION_S = 8.0;
    private static final double TELEOP_S = 120.0;
    public static final double TELEOP_START_S = AUTO_S + TRANSITION_S;
    public static final double MATCH_END_S = TELEOP_START_S + TELEOP_S;

    // the agents' drive: estimates until scouting
    private static final double AGENT_MASS_KG = 15.0;
    public static final double AGENT_MAX_MPS = 1.5;
    private static final double AGENT_MAX_RAD_PER_S = 4.0;
    public static final double AGENT_TAU_S = 0.15;
    private static final double AGENT_MU = 0.9;
    private static final double G = 9.80665;

    /** An approach speed into an opponent at or above this is a ram (G420 stand-in, m/s). */
    private static final double RAM_MPS = 1.0;
    /** Two contact normals at least this opposed mean the robot between them is held (a PIN). */
    private static final double PIN_DOT = -0.5;
    /** Agent setup at add time (a donor stages its pre-loads). */
    public interface Setup {
        void setup(Arena arena, SimAgent self);
    }

    /** An agent policy that takes balls off the floor with its intake. */
    public interface Collector {
        /** True when the agent would take {@code b} (its color rules, room). */
        boolean wants(SimAgent self, Ball b);

        /** The arena took {@code b} off the floor for the agent. */
        void captured(SimAgent self, Ball b);
    }

    private final SimWorld world;
    private final BallWorld balls;
    private final SplittableRandom rng;
    final ContactSolver solver = new ContactSolver(FieldConfig.FIELD_SIZE_M);
    private final FieldBlockers blockers;
    private final int nStatic;
    private final int hiveFirst;
    private final int hiveCount;
    /** Null with the balls off. */
    private final BallContacts ballContacts;

    private final SimAgent[] agents = new SimAgent[MAX_AGENTS];
    private final int[] agentBody = new int[MAX_AGENTS];
    private final boolean[] held = new boolean[MAX_AGENTS];
    private final int[] blockerBox = new int[MAX_AGENTS];
    private int count;
    private int chassisBody;

    /** Sim seconds at the AUTO start (match time 0). */
    public double matchStartS;
    /** Our chassis half side (m): a square footprint, as in the ball world. */
    public final double chassisHalfM = FieldPoints.ROBOT_LENGTH_MM / 2000.0;

    public long steps;
    public long hiveContactSteps;
    public int rams;
    public double opponentContactS;
    public double partnerContactS;
    /** The hardest hit between us and the partner: closing speed along the contact normal (m/s). */
    public double partnerImpactMps;
    public double maxDepthM;
    public long nanCommands;
    public int agentShots;
    public int agentMade;
    private final PinWatch[] weOnThem = new PinWatch[MAX_AGENTS];
    private final PinWatch[] themOnUs = new PinWatch[MAX_AGENTS];
    private final boolean[] touching = new boolean[MAX_AGENTS];
    private final boolean[] ramming = new boolean[MAX_AGENTS];
    private final double[] nC2A = new double[2 * MAX_AGENTS];
    private static final int MAX_HOLD = 6;
    private final double[] agentHoldN = new double[2 * MAX_HOLD * MAX_AGENTS];
    private final int[] agentHolds = new int[MAX_AGENTS];
    private final double[] chassisHoldN = new double[2 * MAX_HOLD];
    private int chassisHolds;
    private long nowNs;

    private final double[] cmd = new double[3];
    private final double[] preVx = new double[MAX_AGENTS];
    private final double[] preVy = new double[MAX_AGENTS];

    private Arena(SimWorld world) {
        this.world = world;
        this.balls = world.balls();
        this.rng = new SplittableRandom(world.arenaSeed);
        this.blockers = FieldBlockers.of(world);
        blockers.robotsOff();
        double[] hiveBox = new double[6 * 4];
        double[] pipes = new double[4 * 3];
        hiveCount = FieldBlockers.hiveContactBoxes(hiveBox);
        hiveFirst = solver.n;
        for (int i = 0; i < hiveCount; i++) {
            solver.addBox(hiveBox[4 * i], hiveBox[4 * i + 1],
                    StrictMath.atan2(SimTruth.frameSin, SimTruth.frameCos), hiveBox[4 * i + 2], hiveBox[4 * i + 3], 0.0, 0.0);
        }
        int np = FieldBlockers.flowerPipes(pipes);
        for (int i = 0; i < np; i++) {
            solver.addCircle(pipes[3 * i], pipes[3 * i + 1], pipes[3 * i + 2]);
        }
        nStatic = solver.n;
        for (int i = 0; i < MAX_AGENTS; i++) {
            weOnThem[i] = new PinWatch();
            themOnUs[i] = new PinWatch();
        }
        ballContacts = balls == null ? null : new BallContacts(balls, hiveBox, hiveCount, pipes);
        if (balls != null) {
            balls.physical = true;
        }
        nowNs = world.nowNs();
    }

    /** A new arena set as {@code world}'s arena. */
    public static Arena attach(SimWorld world) {
        Arena a = new Arena(world);
        world.arena = a;
        return a;
    }

    /** The world's arena (it must be an {@code Arena}). */
    public static Arena of(SimWorld world) {
        return (Arena) world.arena;
    }

    /**
     * Adds an agent of the largest legal size with {@code policy}; a {@link Setup} policy runs its setup now.
     */
    public SimAgent add(boolean red, boolean partner, double xM, double yM, double headingRad, AgentPolicy policy) {
        if (count >= MAX_AGENTS) {
            throw new IllegalStateException("at most " + MAX_AGENTS + " agents");
        }
        SimAgent a = new SimAgent(count, red, partner, xM, yM, headingRad);
        a.xM = Math.max(SimTruth.wall[0] + a.halfSideM, Math.min(SimTruth.wall[1] - a.halfSideM, xM));   // set down inside the walls
        a.yM = Math.max(SimTruth.wall[2] + a.halfSideM, Math.min(SimTruth.wall[3] - a.halfSideM, yM));
        a.policy = policy;
        agents[count] = a;
        blockerBox[count] = blockers.addRobot(xM, yM, headingRad, a.halfSideM);
        count++;
        if (policy instanceof Setup) {
            ((Setup) policy).setup(this, a);
        }
        return a;
    }

    /**
     * Replaces the scenario's static partner box with a driving partner agent at the same pose; null when the run has no
     * partner.
     */
    public SimAgent replacePartner(AgentPolicy policy) {
        double[] p = new double[3];
        if (!world.partnerPose(p)) {
            return null;
        }
        boolean red = world.options.alliance == Alliance.RED;
        return add(red, true, p[0], p[1], p[2], policy);
    }

    /** A TELEOP-only run: match time is {@link #TELEOP_START_S} now. */
    public void teleopStartsNow() {
        matchStartS = world.nowS() - TELEOP_START_S;
    }

    @Override
    public int agentCount() {
        return count;
    }

    @Override
    public SimAgent agent(int i) {
        if (i < 0 || i >= count) {
            throw new IndexOutOfBoundsException("agent " + i);
        }
        return agents[i];
    }

    /** The ball world (null with balls off). */
    public BallWorld balls() {
        return balls;
    }

    /** The arena's seeded stream; policies draw from it too. */
    public SplittableRandom rng() {
        return rng;
    }

    /** Turns agent {@code a}'s intake on or off (a {@link Collector} policy takes balls only while on). */
    public void intake(SimAgent a, boolean on) {
        a.intakeOn = on;
    }

    /** Balls the agents took off the floor. */
    public int agentCaptures() {
        return ballContacts == null ? 0 : ballContacts.captures;
    }

    /** True while agent {@code a} touches our chassis. */
    public boolean touchingUs(SimAgent a) {
        return touching[a.id];
    }

    /** The PIN clock of agent {@code a} on our robot (s, 0 with none). */
    public double pinOnUsS(SimAgent a) {
        return themOnUs[a.id].active() ? themOnUs[a.id].pinS() : 0.0;
    }

    /** Our PIN clock on agent {@code a}. */
    public PinWatch pinOnThem(SimAgent a) {
        return weOnThem[a.id];
    }

    /** MAJORs from our PINs (every opponent). */
    public int pinMajors() {
        int m = 0;
        for (int i = 0; i < count; i++) {
            if (!agents[i].partner) {
                m += weOnThem[i].majors();
            }
        }
        return m;
    }

    /** The longest PIN we held on an opponent (s). */
    public double maxPinS() {
        double m = 0.0;
        for (int i = 0; i < count; i++) {
            if (!agents[i].partner) {
                m = Math.max(m, weOnThem[i].maxPinS);
            }
        }
        return m;
    }

    /** An agent's shot: in the CELL with the given chance, else a miss that drops near the HIVE base. */
    public void agentShoot(SimAgent a, int piece, Alliance color, double hitRate) {
        agentShots++;
        if (balls == null) {
            return;
        }
        int hive = a.red ? Hives.RED : Hives.BLUE;
        if (rng.nextDouble() < hitRate) {
            agentMade++;
            balls.agentShotInCell(hive, piece, color, nowNs);
            return;
        }
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double side = a.yM < mid ? -1.0 : 1.0;
        double x = mid + (rng.nextDouble() - 0.5) * FieldConfig.HIVE_FRAME_WIDTH_M;
        double y = mid + side * (FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + 0.1 + 0.4 * rng.nextDouble());
        Ball b = balls.spawn(piece, color, x, y);
        if (b != null) {
            b.vx = (rng.nextDouble() - 0.5) * 0.6;
            b.vy = side * 0.3;
        }
    }

    @Override
    public void step(SimWorld w, double h, long tNs) {
        nowNs = tNs;
        double t = tNs * 1e-9 - matchStartS;
        for (int i = 0; i < count; i++) {
            SimAgent a = agents[i];
            cmd[0] = 0.0;
            cmd[1] = 0.0;
            cmd[2] = 0.0;
            a.policy.command(a, w, t, cmd);
            if (a.brakeG > 0.0) {
                brake(a, h);
            } else {
                drive(a, h);
            }
        }
        solveRobots(w, h);
        events(h, tNs);
        if (ballContacts != null) {
            for (int i = 0; i < count; i++) {
                SimAgent a = agents[i];
                balls.other(i, a.xM, a.yM, a.headingRad, a.vxMps, a.vyMps, a.omegaRadPerS, a.halfSideM);
            }
            ballContacts.step(agents, count, h);
        }
        for (int i = 0; i < count; i++) {
            SimAgent a = agents[i];
            blockers.moveBox(blockerBox[i], a.xM, a.yM, a.headingRad);
        }
        steps++;
    }

    /** A braked robot: friction stops it and never drives it. */
    private static void brake(SimAgent a, double h) {
        double dv = a.brakeG * G * h;
        double v = Math.sqrt(a.vxMps * a.vxMps + a.vyMps * a.vyMps);
        double k = v > dv ? 1.0 - dv / v : 0.0;
        a.vxMps *= k;
        a.vyMps *= k;
        double dw = dv / a.halfSideM;
        a.omegaRadPerS = Math.signum(a.omegaRadPerS) * Math.max(0.0, Math.abs(a.omegaRadPerS) - dw);
        a.xM += a.vxMps * h;
        a.yM += a.vyMps * h;
        a.headingRad += a.omegaRadPerS * h;
    }

    private void drive(SimAgent a, double h) {
        double cvx = cmd[0];
        double cvy = cmd[1];
        double cw = cmd[2];
        if (!(Double.isFinite(cvx) && Double.isFinite(cvy) && Double.isFinite(cw))) {
            nanCommands++;
            cvx = 0.0;
            cvy = 0.0;
            cw = 0.0;
        }
        double s = Math.sqrt(cvx * cvx + cvy * cvy);
        if (s > AGENT_MAX_MPS) {
            cvx *= AGENT_MAX_MPS / s;
            cvy *= AGENT_MAX_MPS / s;
        }
        cw = Math.max(-AGENT_MAX_RAD_PER_S, Math.min(AGENT_MAX_RAD_PER_S, cw));
        double ax = (cvx - a.vxMps) / AGENT_TAU_S;
        double ay = (cvy - a.vyMps) / AGENT_TAU_S;
        double amax = AGENT_MU * G;
        double am = Math.sqrt(ax * ax + ay * ay);
        if (am > amax) {
            ax *= amax / am;
            ay *= amax / am;
        }
        double alphaMax = amax / a.halfSideM;
        double alpha = Math.max(-alphaMax, Math.min(alphaMax, (cw - a.omegaRadPerS) / AGENT_TAU_S));
        // an implicit step so a large h never overshoots the command
        double k = Math.min(1.0, h / AGENT_TAU_S);
        double dvx = ax * h;
        double dvy = ay * h;
        if (Math.abs(dvx) > Math.abs(cvx - a.vxMps)) {
            dvx = (cvx - a.vxMps) * k;
        }
        if (Math.abs(dvy) > Math.abs(cvy - a.vyMps)) {
            dvy = (cvy - a.vyMps) * k;
        }
        double dw = alpha * h;
        if (Math.abs(dw) > Math.abs(cw - a.omegaRadPerS)) {
            dw = (cw - a.omegaRadPerS) * k;
        }
        a.vxMps += dvx;
        a.vyMps += dvy;
        a.omegaRadPerS += dw;
        a.xM += a.vxMps * h;
        a.yM += a.vyMps * h;
        a.headingRad += a.omegaRadPerS * h;
    }

    private void solveRobots(SimWorld w, double h) {
        ContactSolver s = solver;
        s.keep(nStatic);
        SimChassis c = w.chassis;
        double chassisSide = 2.0 * chassisHalfM;
        chassisBody = s.addBox(c.xM, c.yM, c.headingRad, chassisHalfM, chassisHalfM, QbConfig.Mass.TOTAL_KG,
                QbConfig.Mass.YAW_INERTIA_KG_M2 > 0.0 ? QbConfig.Mass.YAW_INERTIA_KG_M2
                        : QbConfig.Mass.TOTAL_KG * chassisSide * chassisSide / 6.0);
        s.vx[chassisBody] = c.vxMps;
        s.vy[chassisBody] = c.vyMps;
        s.w[chassisBody] = c.omegaRadPerS;
        for (int i = 0; i < count; i++) {
            SimAgent a = agents[i];
            double side = 2.0 * a.halfSideM;
            preVx[i] = a.vxMps;
            preVy[i] = a.vyMps;
            int b = s.addBox(a.xM, a.yM, a.headingRad, a.halfSideM, a.halfSideM, AGENT_MASS_KG,
                    AGENT_MASS_KG * side * side / 6.0);
            s.vx[b] = a.vxMps;
            s.vy[b] = a.vyMps;
            s.w[b] = a.omegaRadPerS;
            agentBody[i] = b;
        }
        s.detect();
        heldByBrakes(s);
        for (int k = 0; balls != null && k < balls.presses; k++) {
            double[] p = balls.press;
            int on = balls.pressOn[k];
            if (on > 0 && held[on - 1]) {
                continue;
            }
            s.addSpring(on == 0 ? chassisBody : agentBody[on - 1], p[5 * k], p[5 * k + 1], p[5 * k + 2], p[5 * k + 3],
                    p[5 * k + 4], SimTruth.BALL_STIFFNESS, SimTruth.BALL_COR, h);
        }
        s.solveVelocities();
        s.solvePositions();
        for (int k = 0; k < s.reportCount; k++) {
            maxDepthM = Math.max(maxDepthM, s.reportDepth[k]);
        }
        int cb = chassisBody;
        double dvx = s.vx[cb] - c.vxMps;
        double dvy = s.vy[cb] - c.vyMps;
        double dw = s.w[cb] - c.omegaRadPerS;
        if (dvx != 0.0 || dvy != 0.0 || dw != 0.0 || s.corrX[cb] != 0.0 || s.corrY[cb] != 0.0
                || s.corrTh[cb] != 0.0) {
            c.addContact(dvx, dvy, dw, s.corrX[cb], s.corrY[cb], s.corrTh[cb]);
        }
        for (int i = 0; i < count; i++) {
            SimAgent a = agents[i];
            int b = agentBody[i];
            a.xM = s.x[b];
            a.yM = s.y[b];
            a.headingRad = s.th[b];
            a.vxMps = s.vx[b];
            a.vyMps = s.vy[b];
            a.omegaRadPerS = s.w[b];
        }
    }

    /** Braked robots that balls press on with less than the wheels' grip: they stand still. */
    private void heldByBrakes(ContactSolver s) {
        for (int i = 0; i < count; i++) {
            double fx = 0.0;
            double fy = 0.0;
            for (int k = 0; balls != null && k < balls.presses; k++) {
                if (balls.pressOn[k] == i + 1) {
                    fx += balls.press[5 * k] * balls.press[5 * k + 4] * SimTruth.BALL_STIFFNESS;
                    fy += balls.press[5 * k + 1] * balls.press[5 * k + 4] * SimTruth.BALL_STIFFNESS;
                }
            }
            held[i] = agents[i].vxMps == 0.0 && agents[i].vyMps == 0.0
                    && Math.hypot(fx, fy) < agents[i].brakeG * G * AGENT_MASS_KG;
        }
    }

    private int agentOf(int body) {
        for (int i = 0; i < count; i++) {
            if (agentBody[i] == body) {
                return i;
            }
        }
        return -1;
    }

    private boolean isHive(int body) {
        return body >= hiveFirst && body < hiveFirst + hiveCount;
    }

    private void events(double h, long tNs) {
        ContactSolver s = solver;
        boolean hiveContactNow = false;
        chassisHolds = 0;
        for (int i = 0; i < count; i++) {
            touching[i] = false;
            agentHolds[i] = 0;
        }
        boolean ram = false;
        for (int k = 0; k < s.reportCount; k++) {
            int a = s.reportA[k];
            int b = s.reportB[k];
            double nx = s.reportNx[k];
            double ny = s.reportNy[k];
            boolean aC = a == chassisBody;
            boolean bC = b == chassisBody;
            int ia = a >= 0 ? agentOf(a) : -1;
            int ib = agentOf(b);
            if (aC || bC) {
                int other = aC ? b : a;
                double sx = aC ? nx : -nx; // normal from our chassis to the other body
                double sy = aC ? ny : -ny;
                int j = aC ? ib : ia;
                if (j >= 0) {
                    touching[j] = true;
                    nC2A[2 * j] = sx;
                    nC2A[2 * j + 1] = sy;
                    SimAgent ag = agents[j];
                    if (ag.partner) {
                        partnerImpactMps = Math.max(partnerImpactMps, s.reportImpactMps[k]);
                    }
                    if (!ag.partner && s.reportImpactMps[k] >= RAM_MPS) {
                        // before the solve (our change is still pending): we closed at least as fast as they did
                        SimChassis ch = world.chassis;
                        double ours = ch.vxMps * sx + ch.vyMps * sy;
                        double theirs = -(preVx[j] * sx + preVy[j] * sy);
                        if (ours >= theirs) {
                            ram = true;
                            if (!ramming[j]) {
                                ramming[j] = true;
                                rams++;
                            }
                        }
                    }
                } else {
                    if (isHive(other)) {
                        hiveContactNow = true;
                    }
                    if (chassisHolds < MAX_HOLD) {
                        // the normal from the holder to our chassis
                        chassisHoldN[2 * chassisHolds] = -sx;
                        chassisHoldN[2 * chassisHolds + 1] = -sy;
                        chassisHolds++;
                    }
                }
                continue;
            }
            // agent against a wall, an element, or another agent: a hold on that agent
            if (ib >= 0) {
                addAgentHold(ib, nx, ny);
            }
            if (ia >= 0) {
                addAgentHold(ia, -nx, -ny);
            }
        }
        for (int j = 0; j < count; j++) {
            if (!touching[j]) {
                ramming[j] = false;
            }
        }
        // agents touching us also hold us (for "they pin us") and we hold them
        boolean anyOpp = false;
        boolean anyPartner = false;
        boolean pinOver = false;
        SimChassis c = world.chassis;
        for (int j = 0; j < count; j++) {
            SimAgent ag = agents[j];
            boolean weHoldThem = false;
            boolean theyHoldUs = false;
            if (touching[j]) {
                if (ag.partner) {
                    anyPartner = true;
                } else {
                    anyOpp = true;
                }
                double ux = nC2A[2 * j];
                double uy = nC2A[2 * j + 1];
                for (int m = 0; m < agentHolds[j]; m++) {
                    int o = 2 * (MAX_HOLD * j + m);
                    if (ux * agentHoldN[o] + uy * agentHoldN[o + 1] < PIN_DOT) {
                        weHoldThem = true;
                    }
                }
                for (int m = 0; m < chassisHolds; m++) {
                    if (-ux * chassisHoldN[2 * m] - uy * chassisHoldN[2 * m + 1] < PIN_DOT) {
                        theyHoldUs = true;
                    }
                }
            }
            double gap = Math.max(0.0, Math.hypot(ag.xM - c.xM, ag.yM - c.yM) - chassisHalfM - ag.halfSideM);
            boolean opp = !ag.partner;
            weOnThem[j].step(h, opp && weHoldThem, gap, c.xM, c.yM, ag.xM, ag.yM, opp && theyHoldUs);
            themOnUs[j].step(h, opp && theyHoldUs, gap, ag.xM, ag.yM, c.xM, c.yM, opp && weHoldThem);
            if (opp && weOnThem[j].over()) {
                pinOver = true;
            }
        }
        if (anyOpp) {
            opponentContactS += h;
        }
        if (anyPartner) {
            partnerContactS += h;
        }
        if (hiveContactNow) {
            hiveContactSteps++;
        }
        if (balls != null) {
            balls.referee().contact(tNs, hiveContactNow, ram, pinOver, pinMajors());
        }
    }

    private void addAgentHold(int j, double nx, double ny) {
        int m = agentHolds[j];
        if (m >= MAX_HOLD) {
            return;
        }
        int o = 2 * (MAX_HOLD * j + m);
        agentHoldN[o] = nx;
        agentHoldN[o + 1] = ny;
        agentHolds[j] = m + 1;
    }

    /** True when every agent pose and velocity is finite. */
    public boolean finite() {
        for (int i = 0; i < count; i++) {
            SimAgent a = agents[i];
            if (!(Double.isFinite(a.xM) && Double.isFinite(a.yM) && Double.isFinite(a.headingRad)
                    && Double.isFinite(a.vxMps) && Double.isFinite(a.vyMps) && Double.isFinite(a.omegaRadPerS))) {
                return false;
            }
        }
        return true;
    }

    /** A hash of the arena's state (the agents and the event counters). */
    public long hash() {
        long h = 1125899906842597L;
        for (int i = 0; i < count; i++) {
            SimAgent a = agents[i];
            h = mix(h, a.xM);
            h = mix(h, a.yM);
            h = mix(h, a.headingRad);
            h = mix(h, a.vxMps);
            h = mix(h, a.vyMps);
            h = mix(h, a.omegaRadPerS);
            h = mix(h, (long) a.held);
        }
        h = mix(h, steps);
        h = mix(h, hiveContactSteps);
        h = mix(h, (long) rams);
        h = mix(h, opponentContactS);
        h = mix(h, agentCaptures() + 31L * agentMade);
        return h;
    }

    private static long mix(long h, double v) {
        return mix(h, Double.doubleToRawLongBits(v));
    }

    private static long mix(long h, long v) {
        h ^= v;
        h *= 0x100000001b3L;
        return h ^ (h >>> 29);
    }
}
