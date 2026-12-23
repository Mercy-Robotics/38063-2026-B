package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.sim.FieldBlockers;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;

import java.util.SplittableRandom;

/**
 * The sim arena (AUTONOMY.md 11.1, lane D): other robots and their policies, and the contact physics between our robot,
 * the agents, the perimeter walls, the HIVE base (legs and foot bars), the FLOWER pipes, and the balls.
 * {@code SimWorld.advanceToNs} steps it after the plants and the ball world on every physics step.
 *
 * <p>Each step, in order:
 * <ol>
 * <li>each agent's policy commands a field velocity; a simple drive tracks it (time constant {@link #AGENT_TAU_S}, its
 * push capped by traction {@link #AGENT_MU} m g, so a stronger robot can shove it) and moves the agent;</li>
 * <li>the {@link ContactSolver} resolves robot-robot, robot-wall, and robot-HIVE contact for our chassis and the
 * agents; our chassis gets the velocity change and the overlap correction through {@link SimChassis#addContact},
 * which the drive plant applies on its next step (so a push slows and turns us, and the Pinpoint and the IMU see
 * it);</li>
 * <li>the contact report becomes events: HIVE contact (G417), rams into an opponent (G420), and PIN clocks both ways
 * ({@link PinWatch}, G421), passed to the referee when the ball world runs, and kept here otherwise;</li>
 * <li>floor balls are pushed by the agents (and captured by an agent whose intake is on), bounce off the HIVE base and
 * the FLOWER pipes, and hit each other ({@link #BALL_COR}); the ball world's own rolling, wall bounce, and our robot's
 * push run before, in its physical mode;</li>
 * <li>each agent's box moves in {@link FieldBlockers}, so it blocks the wall cones and the camera.</li>
 * </ol>
 *
 * <p>Deterministic: one {@code SplittableRandom} from {@code SimWorld.arenaSeed} (drawn only here, and only when an
 * arena is set). Preallocated: a step allocates nothing ({@code ArenaBudgetTest}). Match time for the policies is the
 * sim time minus {@link #matchStartS} (AUTO 0 to 30 s, the transition to 38 s, TELEOP to 158 s).
 */
public final class Arena implements SimArena {
    /** Agents at most (partner plus two opponents, plus one spare). */
    public static final int MAX_AGENTS = 4;
    /** Manual Table 9-1 periods (s): AUTO, the transition, TELEOP. */
    public static final double AUTO_S = 30.0;
    public static final double TRANSITION_S = 8.0;
    public static final double TELEOP_S = 120.0;
    public static final double TELEOP_START_S = AUTO_S + TRANSITION_S;
    public static final double MATCH_END_S = TELEOP_START_S + TELEOP_S;

    // agent drive [est until scouting numbers]
    public static final double AGENT_MASS_KG = 15.0;
    public static final double AGENT_MAX_MPS = 1.5;
    public static final double AGENT_MAX_RAD_PER_S = 4.0;
    public static final double AGENT_TAU_S = 0.15;
    public static final double AGENT_MU = 0.9;
    static final double G = 9.80665;

    /** An approach speed into an opponent at or above this is a ram (G420 stand-in, m/s) [est]. */
    public static final double RAM_MPS = 1.0;
    /** Two contact normals at least this opposed mean the robot between them is held (a PIN). */
    public static final double PIN_DOT = -0.5;
    /** Ball-ball, ball-element, and ball-agent restitution [est]. */
    public static final double BALL_COR = 0.6;
    public static final double BALL_STATIC_COR = 0.4;
    public static final double BALL_AGENT_COR = 0.3;

    /** Agent setup at add time (a donor stages its pre-loads). */
    public interface Setup {
        void setup(Arena arena, SimAgent self);
    }

    /** An agent policy that takes balls off the floor with its intake. */
    public interface Collector {
        /** True when the agent would take {@code b} (its color rules, room). */
        boolean wants(SimAgent self, Ball b);

        /** The arena took {@code b} for the agent (it is off the floor now). */
        void captured(SimAgent self, Ball b);
    }

    private final SimWorld world;
    private final BallWorld balls;
    private final SplittableRandom rng;
    public final ContactSolver solver = new ContactSolver(FieldConfig.FIELD_SIZE_M);
    private final FieldBlockers blockers;
    private final int nStatic;
    private final int hiveFirst;
    private final int hiveCount;
    private final double[] hiveBox = new double[6 * 4];
    private final double[] pipes = new double[4 * 3];

    private final SimAgent[] agents = new SimAgent[MAX_AGENTS];
    private final int[] agentBody = new int[MAX_AGENTS];
    private final int[] blockerBox = new int[MAX_AGENTS];
    private final boolean[] intake = new boolean[MAX_AGENTS];
    private int count;
    private int chassisBody = -1;

    /** Sim seconds at the AUTO start (match time 0). */
    public double matchStartS;
    /** Our chassis takes part in the contact (false: agents only, our robot passes through as before). */
    public boolean chassisContact = true;
    /** Ball contacts on (agents, HIVE, FLOWERs, ball-ball). */
    public boolean ballContacts = true;
    /** Our chassis half side (m): the robot's length over 2 (a square footprint, as the ball world). */
    public final double chassisHalfM = FieldPoints.ROBOT_LENGTH_MM / 2000.0;

    // ---- events
    public long steps;
    public long hiveContactSteps;
    public int rams;
    public double opponentContactS;
    public double partnerContactS;
    public double maxDepthM;
    public long nanCommands;
    public int agentCaptures;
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
    private final int[] chassisHoldFrom = new int[MAX_HOLD];
    private int chassisHolds;
    private boolean hiveContactNow;
    private long nowNs;

    private final double[] cmd = new double[3];
    private final double[] preVx = new double[MAX_AGENTS];
    private final double[] preVy = new double[MAX_AGENTS];

    /** A new arena on {@code world} (not attached; see {@link #attach}). */
    public Arena(SimWorld world) {
        this.world = world;
        this.balls = world.balls();
        this.rng = new SplittableRandom(world.arenaSeed);
        this.blockers = FieldBlockers.of(world);
        blockers.robotsOff();
        hiveCount = FieldBlockers.hiveContactBoxes(hiveBox);
        hiveFirst = solver.n;
        for (int i = 0; i < hiveCount; i++) {
            solver.addBox(hiveBox[4 * i], hiveBox[4 * i + 1], 0.0, hiveBox[4 * i + 2], hiveBox[4 * i + 3], 0.0, 0.0);
        }
        int np = FieldBlockers.flowerPipes(pipes);
        for (int i = 0; i < np; i++) {
            solver.addCircle(pipes[3 * i], pipes[3 * i + 1], pipes[3 * i + 2], 0.0);
        }
        nStatic = solver.n;
        for (int i = 0; i < MAX_AGENTS; i++) {
            weOnThem[i] = new PinWatch();
            themOnUs[i] = new PinWatch();
        }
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
     * Adds an agent (half side {@code SimAgent.MAX_HALF_SIDE_M}, the manual's 18 in) with {@code policy}; a
     * {@link Setup} policy runs its setup now. Returns the agent.
     */
    public SimAgent add(boolean red, boolean partner, double xM, double yM, double headingRad, AgentPolicy policy) {
        if (count >= MAX_AGENTS) {
            throw new IllegalStateException("at most " + MAX_AGENTS + " agents");
        }
        SimAgent a = new SimAgent(count, red, partner, xM, yM, headingRad);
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
     * Replaces the scenario's static partner box ({@code SimWorld.partnerRobot}) with a driving partner agent at the
     * same pose; returns it, or null when the run has no partner.
     */
    public SimAgent replacePartner(AgentPolicy policy) {
        double[] p = new double[3];
        if (!world.partnerPose(p)) {
            return null;
        }
        boolean red = world.options.alliance == org.firstinspires.ftc.teamcode.game.Alliance.RED;
        return add(red, true, p[0], p[1], p[2], policy);
    }

    /** Sets the match start to TELEOP's start now (a TELEOP-only run): match time = {@link #TELEOP_START_S} now. */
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

    public SimWorld world() {
        return world;
    }

    /** The ball world (null with balls off). */
    public BallWorld balls() {
        return balls;
    }

    /** The arena's seeded stream (policies draw from it). */
    public SplittableRandom rng() {
        return rng;
    }

    /** The end of the last step (sim ns). */
    public long nowNs() {
        return nowNs;
    }

    /** Match time now (s). */
    public double matchS() {
        return nowNs * 1e-9 - matchStartS;
    }

    /** Turns agent {@code a}'s intake on or off (a {@link Collector} policy takes balls only while on). */
    public void intake(SimAgent a, boolean on) {
        intake[a.id] = on;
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
    public void agentShoot(SimAgent a, int piece, org.firstinspires.ftc.teamcode.game.Alliance color, double hitRate) {
        agentShots++;
        if (balls == null) {
            return;
        }
        int hive = a.red ? org.firstinspires.ftc.teamcode.sim.ball.Hives.RED
                : org.firstinspires.ftc.teamcode.sim.ball.Hives.BLUE;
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

    // ------------------------------------------------------------------------------------------------ step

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
            drive(a, h);
        }
        solveRobots(w, h);
        events(h, tNs);
        if (ballContacts && balls != null) {
            ballPass();
        }
        for (int i = 0; i < count; i++) {
            SimAgent a = agents[i];
            blockers.moveBox(blockerBox[i], a.xM, a.yM, a.headingRad);
        }
        steps++;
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
        chassisBody = -1;
        if (chassisContact) {
            double side = 2.0 * chassisHalfM;
            chassisBody = s.addBox(c.xM, c.yM, c.headingRad, chassisHalfM, chassisHalfM, QbConfig.Mass.TOTAL_KG,
                    QbConfig.Mass.YAW_INERTIA_KG_M2 > 0.0 ? QbConfig.Mass.YAW_INERTIA_KG_M2
                            : QbConfig.Mass.TOTAL_KG * side * side / 6.0);
            s.vx[chassisBody] = c.vxMps;
            s.vy[chassisBody] = c.vyMps;
            s.w[chassisBody] = c.omegaRadPerS;
        }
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
        s.solveVelocities();
        s.solvePositions();
        for (int k = 0; k < s.reportCount; k++) {
            maxDepthM = Math.max(maxDepthM, s.reportDepth[k]);
        }
        if (chassisBody >= 0) {
            int b = chassisBody;
            double dvx = s.vx[b] - c.vxMps;
            double dvy = s.vy[b] - c.vyMps;
            double dw = s.w[b] - c.omegaRadPerS;
            if (dvx != 0.0 || dvy != 0.0 || dw != 0.0 || s.corrX[b] != 0.0 || s.corrY[b] != 0.0
                    || s.corrTh[b] != 0.0) {
                c.addContact(dvx, dvy, dw, s.corrX[b], s.corrY[b], s.corrTh[b]);
            }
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
        hiveContactNow = false;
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
            boolean aC = a == chassisBody && a >= 0;
            boolean bC = b == chassisBody && b >= 0;
            int ia = a >= 0 ? agentOf(a) : -1;
            int ib = agentOf(b);
            if (aC || bC) {
                int other = aC ? b : a;
                double sx = aC ? nx : -nx;     // normal from our chassis to the other body
                double sy = aC ? ny : -ny;
                int j = aC ? ib : ia;
                if (j >= 0) {
                    touching[j] = true;
                    nC2A[2 * j] = sx;
                    nC2A[2 * j + 1] = sy;
                    SimAgent ag = agents[j];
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
                    if (other >= 0 && isHive(other)) {
                        hiveContactNow = true;
                    }
                    if (chassisHolds < MAX_HOLD) {
                        // the normal from the holder to our chassis
                        chassisHoldN[2 * chassisHolds] = -sx;
                        chassisHoldN[2 * chassisHolds + 1] = -sy;
                        chassisHoldFrom[chassisHolds] = -1;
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

    /** True when our chassis touched the HIVE base in the last step. */
    public boolean hiveContactNow() {
        return hiveContactNow;
    }

    // ------------------------------------------------------------------------------------------------ balls

    private void ballPass() {
        BallWorld bw = balls;
        int n = bw.size();
        for (int i = 0; i < n; i++) {
            Ball b = bw.ball(i);
            if (b.where != Ball.Where.FLOOR) {
                continue;
            }
            if (agentsOnBall(b)) {
                continue; // captured
            }
            hiveOnBall(b);
        }
        // ball-ball
        for (int i = 0; i < n; i++) {
            Ball p = bw.ball(i);
            if (p.where != Ball.Where.FLOOR) {
                continue;
            }
            double rp = p.radius();
            for (int j = i + 1; j < n; j++) {
                Ball q = bw.ball(j);
                if (q.where != Ball.Where.FLOOR) {
                    continue;
                }
                double dx = q.x - p.x;
                double dy = q.y - p.y;
                double rr = rp + q.radius();
                if (Math.abs(dx) >= rr || Math.abs(dy) >= rr) {
                    continue;
                }
                double d2 = dx * dx + dy * dy;
                if (d2 >= rr * rr) {
                    continue;
                }
                double d = Math.sqrt(d2);
                double nx = d > 1e-12 ? dx / d : 1.0;
                double ny = d > 1e-12 ? dy / d : 0.0;
                double ip = 1.0 / p.massKg();
                double iq = 1.0 / q.massKg();
                double vn = (q.vx - p.vx) * nx + (q.vy - p.vy) * ny;
                if (vn < 0.0) {
                    double imp = -(1.0 + BALL_COR) * vn / (ip + iq);
                    p.vx -= imp * ip * nx;
                    p.vy -= imp * ip * ny;
                    q.vx += imp * iq * nx;
                    q.vy += imp * iq * ny;
                }
                double over = rr - d;
                double sp = over * ip / (ip + iq);
                double sq = over * iq / (ip + iq);
                p.x -= sp * nx;
                p.y -= sp * ny;
                q.x += sq * nx;
                q.y += sq * ny;
            }
        }
        for (int i = 0; i < n; i++) {
            Ball b = bw.ball(i);
            if (b.where == Ball.Where.FLOOR) {
                BallWorld.keepInFieldPhysical(b);
            }
        }
    }

    /** The agents push (or take) floor ball {@code b}; true when an agent took it. */
    private boolean agentsOnBall(Ball b) {
        double r = b.radius();
        for (int j = 0; j < count; j++) {
            SimAgent a = agents[j];
            double c = StrictMath.cos(a.headingRad);
            double s = StrictMath.sin(a.headingRad);
            double dx = b.x - a.xM;
            double dy = b.y - a.yM;
            double lim = a.halfSideM + r;
            if (Math.abs(dx) > lim * 1.5 || Math.abs(dy) > lim * 1.5) {
                continue;
            }
            double fx = c * dx + s * dy;
            double fy = -s * dx + c * dy;
            // the intake mouth on the front face
            if (intake[j] && fx >= a.halfSideM - 0.03 && fx <= a.halfSideM + r + 0.02
                    && Math.abs(fy) <= a.halfSideM - 0.02 && a.policy instanceof Collector) {
                Collector col = (Collector) a.policy;
                if (col.wants(a, b) && balls.agentCapture(b)) {
                    a.held++;
                    agentCaptures++;
                    col.captured(a, b);
                    return true;
                }
            }
            double h = a.halfSideM;
            double qx = Math.max(-h, Math.min(h, fx));
            double qy = Math.max(-h, Math.min(h, fy));
            double ex = fx - qx;
            double ey = fy - qy;
            double e2 = ex * ex + ey * ey;
            double nlx;
            double nly;
            double lx;
            double ly;
            if (e2 > 1e-18) {
                double e = Math.sqrt(e2);
                if (e >= r) {
                    continue;
                }
                nlx = ex / e;
                nly = ey / e;
                lx = qx + nlx * r;
                ly = qy + nly * r;
            } else {
                double px = h - Math.abs(fx);
                double py = h - Math.abs(fy);
                if (px < py) {
                    nlx = fx < 0.0 ? -1.0 : 1.0;
                    nly = 0.0;
                    lx = nlx * (h + r);
                    ly = fy;
                } else {
                    nlx = 0.0;
                    nly = fy < 0.0 ? -1.0 : 1.0;
                    lx = fx;
                    ly = nly * (h + r);
                }
            }
            b.x = a.xM + c * lx - s * ly;
            b.y = a.yM + s * lx + c * ly;
            double rx = b.x - a.xM;
            double ry = b.y - a.yM;
            double sx = a.vxMps - a.omegaRadPerS * ry;
            double sy = a.vyMps + a.omegaRadPerS * rx;
            BallWorld.bounce(b, c * nlx - s * nly, s * nlx + c * nly, sx, sy, BALL_AGENT_COR);
        }
        return false;
    }

    /** Floor ball {@code b} against the HIVE base boxes and the FLOWER pipes (static). */
    private void hiveOnBall(Ball b) {
        double r = b.radius();
        for (int i = 0; i < hiveCount; i++) {
            double cx = hiveBox[4 * i];
            double cy = hiveBox[4 * i + 1];
            double hx = hiveBox[4 * i + 2];
            double hy = hiveBox[4 * i + 3];
            double fx = b.x - cx;
            double fy = b.y - cy;
            if (Math.abs(fx) >= hx + r || Math.abs(fy) >= hy + r) {
                continue;
            }
            double qx = Math.max(-hx, Math.min(hx, fx));
            double qy = Math.max(-hy, Math.min(hy, fy));
            double ex = fx - qx;
            double ey = fy - qy;
            double e2 = ex * ex + ey * ey;
            double nx;
            double ny;
            if (e2 > 1e-18) {
                double e = Math.sqrt(e2);
                if (e >= r) {
                    continue;
                }
                nx = ex / e;
                ny = ey / e;
                b.x = cx + qx + nx * r;
                b.y = cy + qy + ny * r;
            } else {
                double px = hx - Math.abs(fx);
                double py = hy - Math.abs(fy);
                if (px < py) {
                    nx = fx < 0.0 ? -1.0 : 1.0;
                    ny = 0.0;
                    b.x = cx + nx * (hx + r);
                } else {
                    nx = 0.0;
                    ny = fy < 0.0 ? -1.0 : 1.0;
                    b.y = cy + ny * (hy + r);
                }
            }
            BallWorld.bounce(b, nx, ny, 0.0, 0.0, BALL_STATIC_COR);
        }
        for (int i = 0; i < 4; i++) {
            double dx = b.x - pipes[3 * i];
            double dy = b.y - pipes[3 * i + 1];
            double rr = r + pipes[3 * i + 2];
            double d2 = dx * dx + dy * dy;
            if (d2 >= rr * rr) {
                continue;
            }
            double d = Math.sqrt(d2);
            double nx = d > 1e-12 ? dx / d : 1.0;
            double ny = d > 1e-12 ? dy / d : 0.0;
            b.x = pipes[3 * i] + nx * rr;
            b.y = pipes[3 * i + 1] + ny * rr;
            BallWorld.bounce(b, nx, ny, 0.0, 0.0, BALL_STATIC_COR);
        }
    }

    // ------------------------------------------------------------------------------------------------ checks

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

    /** A hash of the arena's state (agents and event counters); with {@code SimWorld.stateHash} it pins a run. */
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
        h = mix(h, agentCaptures + 31L * agentMade);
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
