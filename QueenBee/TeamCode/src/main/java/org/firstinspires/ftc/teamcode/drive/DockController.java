package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * Docks nose-in to a FLOWER for the shovel pull. LINE_UP and WAIT_SWEEP hold the pre-dock pose outside the deploy
 * standoff while the shovel sweeps out; APPROACH drives straight in; CONTACT (a stall, or the measured depth) holds a
 * small push while the shovel seats and drains; BACK_OFF reverses until the standoff is clear. A contact outside the
 * lateral and yaw gates retries once, then REFUSED. Outputs are robot-frame powers before the caps. Field frame, SI.
 */
public final class DockController {
    /** Robot center to the FLOWER axis when docked (m); 0 = not measured, and the dock ends on contact. */
    double axisOffsetM = 0.0; // VERIFY MEASURE
    private static final double DEPLOY_STANDOFF_M = 0.20; // VERIFY MEASURE
    private static final double FRONT_SENSOR_TOL_M = 0.02; // MEASURE
    private static final double DOCK_LATERAL_TOL_M = 0.050; // VERIFY
    private static final double DOCK_YAW_TOL_DEG = 2.0; // VERIFY

    /** Code order is the log order: append only. */
    public enum State { IDLE, LINE_UP, WAIT_SWEEP, APPROACH, CONTACT, BACK_OFF, CLEAR, REFUSED }

    /** Code order is the log order: append only. */
    public enum Refuse { NONE, NO_POSE, TIMEOUT, OFF_CENTER, BLOCKED }

    /** VERIFY */
    public static final double APPROACH_MPS = 0.70;
    /** Touch-down speed, and the braking toward it (m/s^2), from {@link #CONTACT_EARLY_M} before the expected contact. */
    public static final double CONTACT_MPS = 0.20;
    public static final double CONTACT_BRAKE = 1.5;
    public static final double CONTACT_EARLY_M = 0.03;
    /** Static friction (power): the motors' dead zone. */
    public static final double KS_POWER = 0.06;
    public static final double BACK_MPS = 0.50;
    /** Corrections stop over this last distance. */
    public static final double FREEZE_M = 0.08;
    public static final double PRE_EXTRA_M = 0.05;
    public static final double KP_LATERAL = 3.0;
    public static final double KP_YAW = 1.5;
    public static final double MAX_TURN = 0.3;
    /** Stalled: slower than this toward the FLOWER for {@link #STALL_S}. Farther out than {@link #FREEZE_M} it hit something else. */
    public static final double STALL_MPS = 0.05; // a quarter of the touch-down speed
    public static final double STALL_S = 0.1;
    public static final double STALL_ARM_S = 0.3;
    public static final double HOLD_POWER = 0.05;
    public static final double LINE_UP_TIMEOUT_S = 4.0;
    public static final double SWEEP_TIMEOUT_S = 2.5;
    public static final double APPROACH_TIMEOUT_S = 3.0;
    public static final double LINE_UP_TOL_M = 0.07; // the approach takes out the rest
    public static final double LINE_UP_ACROSS_MPS = 0.15;
    public static final double LINE_UP_TOL_RAD = Math.toRadians(1.5);
    public static final int MAX_RETRIES = 1;
    /** Smaller changes of the measured axis are noise. */
    private static final double AIM_STEP_M = 0.005;
    /** The depth while the axis offset is unmeasured: the front extent plus half the FLOWER's top opening. */
    public static final double ESTIMATE_DEPTH_M = QbConfig.Size.EXTENT_FRONT_M + FieldConfig.FLOWER_RING_RADIUS_M + 0.002;
    /** The front face at the axis: deeper is a stall. */
    public static final double MIN_DEPTH_M = QbConfig.Size.EXTENT_FRONT_M;

    private final DriveToPose toPose;

    private State state = State.IDLE;
    private Refuse refuse = Refuse.NONE;
    // the FLOWER axis, the unit normal into its wall, and the docked distance
    private double ax;
    private double ay;
    private double nx;
    private double ny;
    private double noseRad;
    private double depth;
    private boolean measured;
    private double stateS;
    private double stallS;
    private double vCmd;
    private int retries;
    private boolean retrying;
    private double contactX;
    private double contactY;
    private double contactRange = Double.NaN;
    private double lateral = Double.NaN;
    private double yaw = Double.NaN;
    private double along = Double.NaN;
    private double fwd;
    private double left;
    private double turn;

    public DockController(DriveToPose toPose) {
        this.toPose = toPose;
    }

    /** The deploy standoff plus the front sensor's tolerance. */
    public double standoffM() {
        return DEPLOY_STANDOFF_M + FRONT_SENSOR_TOL_M;
    }

    public void start(double axisX, double axisY) {
        ax = axisX;
        ay = axisY;
        // the normal points into the nearest wall
        double toRight = FieldFrames.SIZE_M - axisX;
        double toRear = FieldFrames.SIZE_M - axisY;
        double nearest = Math.min(Math.min(axisX, toRight), Math.min(axisY, toRear));
        nx = nearest == axisX ? -1.0 : nearest == toRight ? 1.0 : 0.0;
        ny = nx != 0.0 ? 0.0 : nearest == axisY ? -1.0 : 1.0;
        noseRad = StrictMath.atan2(ny, nx);
        measured = axisOffsetM > 0.0;
        depth = measured ? axisOffsetM : ESTIMATE_DEPTH_M;
        retries = 0;
        retrying = false;
        refuse = Refuse.NONE;
        contactRange = Double.NaN;
        enter(State.LINE_UP);
    }

    /** The axis as the camera now measures it: followed until the approach freezes its steering. */
    public void aim(double axisX, double axisY) {
        boolean lining = state == State.LINE_UP || state == State.WAIT_SWEEP;
        if (!lining && !(state == State.APPROACH && along - depth > FREEZE_M)
                || Math.hypot(axisX - ax, axisY - ay) < AIM_STEP_M) {
            return;
        }
        ax = axisX;
        ay = axisY;
        if (lining) {
            lineUp();
        }
    }

    private void lineUp() {
        double pre = depth + standoffM() + PRE_EXTRA_M;
        toPose.setGoal(ax - nx * pre, ay - ny * pre, noseRad, noseRad, 0.0, LINE_UP_TOL_M, LINE_UP_TOL_RAD,
                LINE_UP_TIMEOUT_S, 0.6);
    }

    public void cancel() {
        state = State.IDLE;
        toPose.cancel();
        zero();
    }

    private void enter(State s) {
        state = s;
        stateS = 0.0;
        stallS = 0.0;
        if (s == State.LINE_UP) {
            lineUp();
        }
        if (s == State.APPROACH || s == State.BACK_OFF) {
            vCmd = 0.0;
        }
    }

    private void zero() {
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
    }

    /**
     * One loop.
     * @param vx field velocity
     * @param frontRangeM the front range reading (NaN: none this loop)
     * @param sweptOut the shovel has swept out and waits for the dock
     * @param backOffAsked the shovel asks the drive to back off
     * @param accel for the speed ramps (m/s^2)
     */
    public void step(double x, double y, double h, double vx, double vy, double liftKey, double dtS,
                     double frontRangeM, boolean sweptOut, boolean backOffAsked, double accel) {
        zero();
        if (state == State.IDLE || state == State.REFUSED || state == State.CLEAR) {
            return;
        }
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(h)) {
            refuse = Refuse.NO_POSE;
            state = State.REFUSED;
            return;
        }
        double dt = Double.isFinite(dtS) ? Math.max(0.0, dtS) : 0.0;
        stateS += dt;
        double rx = x - ax;
        double ry = y - ay;
        along = -(rx * nx + ry * ny); // out from the wall
        lateral = -rx * ny + ry * nx;
        yaw = FieldFrames.wrapRad(h - noseRad);
        double vAlongIn = Double.isFinite(vx) && Double.isFinite(vy) ? vx * nx + vy * ny : 0.0;
        double vFull = AccelCaps.FULL_POWER_SPEED_MPS;
        double a = Double.isFinite(accel) && accel > 0 ? accel : 1.0;
        if (backOffAsked && (state == State.CONTACT || state == State.APPROACH || state == State.WAIT_SWEEP)) {
            if (state != State.CONTACT) {
                contactX = x;
                contactY = y;
                contactRange = frontRangeM;
            }
            retrying = false;
            enter(State.BACK_OFF);
        }
        switch (state) {
            case LINE_UP:
            case WAIT_SWEEP:
                toPose.step(x, y, h, vx, vy, liftKey, dt);
                fwd = toPose.forward();
                left = toPose.left();
                turn = toPose.turn();
                if (state == State.LINE_UP) {
                    // on the line outside the standoff is enough: no settling at the pre-dock point
                    if (toPose.done() || along - depth >= standoffM() && Math.abs(lateral) <= LINE_UP_TOL_M
                            && Math.abs(-vx * ny + vy * nx) <= LINE_UP_ACROSS_MPS && Math.abs(yaw) <= LINE_UP_TOL_RAD) {
                        enter(State.WAIT_SWEEP);
                    } else if (toPose.timedOut()) {
                        fail(Refuse.TIMEOUT);
                    }
                } else if (sweptOut) {
                    enter(State.APPROACH);
                    vCmd = Math.max(0.0, Math.min(APPROACH_MPS, vAlongIn));
                } else if (stateS > SWEEP_TIMEOUT_S) {
                    fail(Refuse.TIMEOUT);
                }
                break;
            case APPROACH: {
                double remaining = along - depth;
                double vWant = APPROACH_MPS;
                if (measured) {
                    vWant = Math.min(vWant, StrictMath.sqrt(2.0 * a * Math.max(0.0, remaining)));
                } else {
                    vWant = Math.min(vWant, StrictMath.sqrt(CONTACT_MPS * CONTACT_MPS
                            + 2.0 * CONTACT_BRAKE * Math.max(0.0, remaining - CONTACT_EARLY_M)));
                }
                vCmd = Math.min(vWant, vCmd + a * dt);
                boolean frozen = remaining <= FREEZE_M;
                double latV = frozen ? 0.0 : -KP_LATERAL * lateral;
                double t = frozen ? 0.0 : clamp(-KP_YAW * yaw, MAX_TURN);
                // field velocity: in along n, lateral along (-ny, nx)
                double fvx = nx * vCmd + (-ny) * latV;
                double fvy = ny * vCmd + nx * latV;
                robot(fvx, fvy, h, vFull);
                turn = t;
                boolean deep = measured ? remaining <= 0.005 : along <= MIN_DEPTH_M;
                if (stateS >= STALL_ARM_S && vAlongIn < STALL_MPS) {
                    stallS += dt;
                } else {
                    stallS = 0.0;
                }
                if (!frozen && stallS >= STALL_S) {
                    if (retries < MAX_RETRIES) {
                        retries++;
                        retrying = true;
                        contactX = x;
                        contactY = y;
                        contactRange = frontRangeM;
                        enter(State.BACK_OFF);
                    } else {
                        fail(Refuse.BLOCKED);
                    }
                    zero();
                } else if (deep || stallS >= STALL_S) {
                    contactX = x;
                    contactY = y;
                    contactRange = frontRangeM;
                    enter(State.CONTACT);
                    zero();
                    fwd = HOLD_POWER;
                } else if (stateS > APPROACH_TIMEOUT_S) {
                    fail(Refuse.TIMEOUT);
                }
                break;
            }
            case CONTACT:
                if (!inGates()) {
                    if (retries < MAX_RETRIES) {
                        retries++;
                        retrying = true;
                        enter(State.BACK_OFF);
                        break;
                    }
                    fail(Refuse.OFF_CENTER);
                    break;
                }
                fwd = HOLD_POWER;
                break;
            case BACK_OFF: {
                vCmd = Math.min(BACK_MPS, vCmd + a * dt);
                // it stands square at the FLOWER: backward holds with a wrong heading too
                robot(-StrictMath.cos(h) * vCmd, -StrictMath.sin(h) * vCmd, h, vFull);
                boolean clear;
                if (Double.isFinite(frontRangeM) && Double.isFinite(contactRange)) {
                    clear = frontRangeM >= contactRange + standoffM();
                } else {
                    clear = StrictMath.hypot(x - contactX, y - contactY) >= standoffM() || stateS > 3.0;
                }
                // the shovel swings by the distance from the axis
                if (clear && (along - depth >= standoffM() || stateS > 3.0)) {
                    zero();
                    if (retrying && !backOffAsked) {
                        retrying = false;
                        enter(State.LINE_UP);
                    } else {
                        state = State.CLEAR;
                    }
                }
                break;
            }
            default:
                break;
        }
    }

    /** This back-off leads to another LINE_UP, not to CLEAR. */

    private void fail(Refuse r) {
        refuse = r;
        state = State.REFUSED;
        toPose.cancel();
        zero();
    }

    private void robot(double fvx, double fvy, double h, double vFull) {
        double c = StrictMath.cos(h);
        double s = StrictMath.sin(h);
        double v = StrictMath.hypot(fvx, fvy);
        double k = v > 1e-9 ? (KS_POWER / v + (1.0 - KS_POWER) / vFull) : 0.0;
        fwd = (fvx * c + fvy * s) * k;
        left = (-fvx * s + fvy * c) * k;
    }

    private static double clamp(double v, double m) {
        return Math.max(-m, Math.min(m, v));
    }

    public boolean inGates() {
        return Double.isFinite(lateral) && Double.isFinite(yaw) && Math.abs(lateral) <= DOCK_LATERAL_TOL_M
                && Math.abs(yaw) <= Math.toRadians(DOCK_YAW_TOL_DEG);
    }

    /** At contact and inside the gates: the shovel may seat. */
    public boolean docked() {
        return state == State.CONTACT && inGates();
    }

    public State state() {
        return state;
    }

    public Refuse refuse() {
        return refuse;
    }

    public boolean active() {
        return state != State.IDLE && state != State.REFUSED && state != State.CLEAR;
    }

    /** The center's offset from the axis line (m, + to the left of the nose). */
    public double lateralM() {
        return lateral;
    }

    /** The heading error from square. */
    public double yawRad() {
        return yaw;
    }

    /** The center's distance from the axis along the wall normal. */
    public double alongM() {
        return along;
    }

    public double depthM() {
        return depth;
    }

    public double forward() {
        return fwd;
    }

    public double left() {
        return left;
    }

    public double turn() {
        return turn;
    }
}
