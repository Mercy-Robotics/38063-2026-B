package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The FLOWER dock for the shovel v2 pull (M5-PLAN.md G16 and 5.1; PORT-MAP.md 8.2 states, with the v2 numbers
 * [VERIFY SHOVEL-v2]): nose-in to a FLOWER on the perimeter, square to its wall, centered on its axis.
 * <ul>
 *   <li><b>Target</b>: the {@code FieldConfig} FLOWER axis less {@code Shovel.DOCK_AXIS_OFFSET_M} along the wall normal
 *   (the robot center's distance from the axis when docked, [MEASURE on our FLOWER]). With the offset unmeasured (0) the
 *   depth is only an estimate ({@link #ESTIMATE_DEPTH_M}: the front extent plus half the FLOWER's top opening,
 *   AUTO-PLANNER.md 5.1's method with game-manual values) and the dock <b>ends on contact</b> (the drive stall, with the
 *   front range kept for the back-off). No field-CAD number is used.</li>
 *   <li><b>LINE_UP</b>: {@link DriveToPose} to the pre-dock pose, the dock pose moved out by
 *   {@code Shovel.DEPLOY_STANDOFF_M + Shovel.FRONT_SENSOR_TOL_M} (the shovel's deploy gate) plus {@link #PRE_EXTRA_M}.
 *   <b>WAIT_SWEEP</b>: hold there while the shovel sweeps out (SWEEP_OUT to DOCK). <b>APPROACH</b>: straight in at
 *   {@link #APPROACH_MPS} with lateral and yaw correction, frozen over the last {@link #FREEZE_M}. <b>CONTACT</b>: the
 *   stall (or the measured dock depth) ends it; a small push holds the robot on while the shovel seats and drains.
 *   <b>BACK_OFF</b>: when the shovel asks (its BACK_OFF state), straight back until the front range (or the pose) shows
 *   the standoff again; then <b>CLEAR</b>.</li>
 *   <li><b>Gates</b> (spec F8): {@link #inGates()} only within {@code Shovel.DOCK_LATERAL_TOL_M} (50 mm) of the axis line
 *   and {@code Shovel.DOCK_YAW_TOL_DEG} (2 deg) of square; SEAT waits for it. Out of the gates at contact: back off and
 *   line up again once, then REFUSED.</li>
 * </ul>
 * Outputs are robot-frame powers before {@code SpeedBudget} and {@link AccelCaps}. Field frame F, SI. Pure,
 * allocation-free after construction.
 */
public final class DockController {
    /** Dock states. Code order is the log order: append only. */
    public enum State { IDLE, LINE_UP, WAIT_SWEEP, APPROACH, CONTACT, BACK_OFF, CLEAR, REFUSED }

    /** Why the dock stopped (PORT-MAP.md 8.2 refusals in plain words). Code order is the log order: append only. */
    public enum Refuse { NONE, NO_POSE, TIMEOUT, OFF_CENTER }

    /** Straight-in speed (m/s): the v1 0.20 to 0.25 m/s [VERIFY SHOVEL-v2]. */
    public static final double APPROACH_MPS = 0.22;
    /** Back-off speed (m/s) [TUNE]. */
    public static final double BACK_MPS = 0.20;
    /** Corrections freeze over this last distance (m, the v1 80 mm, F13) [VERIFY SHOVEL-v2]. */
    public static final double FREEZE_M = 0.08;
    /** Extra room past the deploy standoff at the pre-dock (m) [TUNE]. */
    public static final double PRE_EXTRA_M = 0.05;
    /** Lateral correction (m/s per m) [TUNE]. */
    public static final double KP_LATERAL = 2.0;
    /** Yaw correction (power per rad) [TUNE]. */
    public static final double KP_YAW = 1.5;
    /** Largest yaw correction power [TUNE]. */
    public static final double MAX_TURN = 0.3;
    /** Stalled: slower than this toward the FLOWER (0.5 in/s, PORT-MAP.md 8.2) ... */
    public static final double STALL_MPS = 0.0127;
    /** ... for this long (s). */
    public static final double STALL_S = 0.2;
    /** The stall is not judged before this much approach time (s): the robot must first get moving. */
    public static final double STALL_ARM_S = 0.3;
    /** Hold push at contact (power, PORT-MAP.md 8.2 HOLD) [TUNE]. */
    public static final double HOLD_POWER = 0.05;
    /** LINE_UP, WAIT_SWEEP, and APPROACH time limits (s) [TUNE]. */
    public static final double LINE_UP_TIMEOUT_S = 4.0;
    public static final double SWEEP_TIMEOUT_S = 2.5;
    public static final double APPROACH_TIMEOUT_S = 3.0;
    /** Line-up tolerances (m, rad) [TUNE]. */
    public static final double LINE_UP_TOL_M = 0.015;
    public static final double LINE_UP_TOL_RAD = Math.toRadians(1.0);
    /** Straight-in radius of the line-up (m) [TUNE]. */
    public static final double LINE_UP_RADIUS_M = 0.25;
    /** Retries after an off-center contact. */
    public static final int MAX_RETRIES = 1;
    /**
     * The dock depth estimate while {@code DOCK_AXIS_OFFSET_M} is unmeasured (m): the front extent plus half the FLOWER's
     * top opening (Competition Manual TU13 9.7, the AUTO-PLANNER.md 5.1 default).
     */
    public static final double ESTIMATE_DEPTH_M = QbConfig.Size.EXTENT_FRONT_M + 0.5 * FieldConfig.FLOWER_TOP_OPENING_M;
    /** The deepest the center may go (m from the axis): the front face at the axis. Past it the dock is a stall. */
    public static final double MIN_DEPTH_M = QbConfig.Size.EXTENT_FRONT_M;

    private final DriveToPose toPose;
    private final TuningView view;
    private final int slotOffset;
    private final int slotStandoff;
    private final int slotSensorTol;
    private final int slotLatTol;
    private final int slotYawTol;
    private final int slotFullSpeed;

    private State state = State.IDLE;
    private Refuse refuse = Refuse.NONE;
    // the FLOWER
    private double ax;
    private double ay;
    private double nx;
    private double ny;
    private double noseRad;
    private double depth;
    private boolean measured;
    // run state
    private double stateS;
    private double stallS;
    private double vCmd;
    private int retries;
    private double contactX;
    private double contactY;
    private double contactRange = Double.NaN;
    private double lateral = Double.NaN;
    private double yaw = Double.NaN;
    private double along = Double.NaN;
    private double fwd;
    private double left;
    private double turn;

    public DockController(DriveToPose toPose, TuningView view) {
        this.toPose = toPose;
        this.view = view;
        slotOffset = view.slotOf("Shovel.DOCK_AXIS_OFFSET_M", 0);
        slotStandoff = view.slotOf("Shovel.DEPLOY_STANDOFF_M", 0);
        slotSensorTol = view.slotOf("Shovel.FRONT_SENSOR_TOL_M", 0);
        slotLatTol = view.slotOf("Shovel.DOCK_LATERAL_TOL_M", 0);
        slotYawTol = view.slotOf("Shovel.DOCK_YAW_TOL_DEG", 0);
        slotFullSpeed = view.slotOf("DriveAccel.FULL_POWER_SPEED_MPS", 0);
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    /** The lateral gate (m). */
    public double lateralTolM() {
        return tuned(slotLatTol, 0.050);
    }

    /** The yaw gate (rad). */
    public double yawTolRad() {
        return Math.toRadians(tuned(slotYawTol, 2.0));
    }

    /** The deploy standoff plus the front sensor's tolerance (m). */
    public double standoffM() {
        return tuned(slotStandoff, 0.20) + tuned(slotSensorTol, 0.02);
    }

    /**
     * The wall-normal unit vector (nose direction, into the wall) of a FLOWER axis on the perimeter: toward the nearest
     * wall. Into {@code out[0..1]}.
     */
    public static void wallNormal(double axisX, double axisY, double[] out) {
        double s = FieldFrames.SIZE_M;
        double dl = axisX;
        double dr = s - axisX;
        double dd = axisY;
        double du = s - axisY;
        double m = Math.min(Math.min(dl, dr), Math.min(dd, du));
        if (m == dl) {
            out[0] = -1.0;
            out[1] = 0.0;
        } else if (m == dr) {
            out[0] = 1.0;
            out[1] = 0.0;
        } else if (m == dd) {
            out[0] = 0.0;
            out[1] = -1.0;
        } else {
            out[0] = 0.0;
            out[1] = 1.0;
        }
    }

    private final double[] n2 = new double[2];

    /** Starts a dock at the FLOWER with axis (axisX, axisY). */
    public void start(double axisX, double axisY) {
        ax = axisX;
        ay = axisY;
        wallNormal(axisX, axisY, n2);
        nx = n2[0];
        ny = n2[1];
        noseRad = StrictMath.atan2(ny, nx);
        double off = tuned(slotOffset, 0.0);
        measured = off > 0.0;
        depth = measured ? off : ESTIMATE_DEPTH_M;
        retries = 0;
        retrying = false;
        refuse = Refuse.NONE;
        contactRange = Double.NaN;
        enter(State.LINE_UP);
    }

    /** Stops: IDLE, zero output. */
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
            double pre = depth + standoffM() + PRE_EXTRA_M;
            toPose.setGoal(ax - nx * pre, ay - ny * pre, noseRad, noseRad, LINE_UP_RADIUS_M, LINE_UP_TOL_M,
                    LINE_UP_TOL_RAD, LINE_UP_TIMEOUT_S, 0.6);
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
     *
     * @param x            pose (F)
     * @param vx           field velocity
     * @param liftKey      the {@link AccelCaps#liftKey}
     * @param dtS          loop time
     * @param frontRangeM  the front range reading (m; NaN when none this loop)
     * @param sweptOut     the shovel has swept out and waits for the dock (its DOCK state or later)
     * @param backOffAsked the shovel asks the drive to back off (its BACK_OFF state)
     * @param accel        the acceleration for the speed ramps (m/s^2; from the {@link AccelCaps} box)
     */
    public void step(double x, double y, double h, double vx, double vy, double liftKey, double dtS,
                     double frontRangeM, boolean sweptOut, boolean backOffAsked, double accel) {
        zero();
        if (state == State.IDLE || state == State.REFUSED || state == State.CLEAR) {
            return;
        }
        if (!finite(x) || !finite(y) || !finite(h)) {
            refuse = Refuse.NO_POSE;
            state = State.REFUSED;
            return;
        }
        double dt = finite(dtS) ? Math.max(0.0, dtS) : 0.0;
        stateS += dt;
        double rx = x - ax;
        double ry = y - ay;
        along = -(rx * nx + ry * ny); // distance of the center from the axis, out from the wall
        lateral = -rx * ny + ry * nx;
        yaw = FieldFrames.wrapRad(h - noseRad);
        double vAlongIn = finite(vx) && finite(vy) ? vx * nx + vy * ny : 0.0;
        double vFull = tuned(slotFullSpeed, QbConfig.Drive.FREE_SPEED_MPS);
        double a = finite(accel) && accel > 0 ? accel : 1.0;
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
                    if (toPose.done()) {
                        enter(State.WAIT_SWEEP);
                    } else if (toPose.timedOut()) {
                        fail(Refuse.TIMEOUT);
                    }
                } else if (sweptOut) {
                    enter(State.APPROACH);
                } else if (stateS > SWEEP_TIMEOUT_S) {
                    fail(Refuse.TIMEOUT);
                }
                break;
            case APPROACH: {
                double remaining = along - depth;
                double vWant = APPROACH_MPS;
                if (measured) {
                    vWant = Math.min(vWant, StrictMath.sqrt(2.0 * a * Math.max(0.0, remaining)));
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
                if (deep || stallS >= STALL_S) {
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
                robot(-nx * vCmd, -ny * vCmd, h, vFull);
                boolean clear;
                if (finite(frontRangeM) && finite(contactRange)) {
                    clear = frontRangeM >= contactRange + standoffM();
                } else {
                    clear = StrictMath.hypot(x - contactX, y - contactY) >= standoffM() || stateS > 3.0;
                }
                if (clear) {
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

    /** The back-off is for a retry after an off-center contact (then LINE_UP again, not CLEAR). */
    private boolean retrying;

    private void fail(Refuse r) {
        refuse = r;
        state = State.REFUSED;
        toPose.cancel();
        zero();
    }

    private void robot(double fvx, double fvy, double h, double vFull) {
        double c = StrictMath.cos(h);
        double s = StrictMath.sin(h);
        fwd = (fvx * c + fvy * s) / vFull;
        left = (-fvx * s + fvy * c) / vFull;
    }

    private static double clamp(double v, double m) {
        return Math.max(-m, Math.min(m, v));
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** Inside the spec's lateral and yaw gates (F8) on the last step. */
    public boolean inGates() {
        return finite(lateral) && finite(yaw) && Math.abs(lateral) <= lateralTolM() && Math.abs(yaw) <= yawTolRad();
    }

    /** Docked: at contact and inside the gates (SEAT may run). */
    public boolean docked() {
        return state == State.CONTACT && inGates();
    }

    public State state() {
        return state;
    }

    public Refuse refuse() {
        return refuse;
    }

    /** True while the dock drives (LINE_UP to BACK_OFF). */
    public boolean active() {
        return state != State.IDLE && state != State.REFUSED && state != State.CLEAR;
    }

    /** The center's offset from the axis line on the last step (m, + to the left of the nose). */
    public double lateralM() {
        return lateral;
    }

    /** The heading error from square on the last step (rad). */
    public double yawRad() {
        return yaw;
    }

    /** The center's distance from the axis along the wall normal on the last step (m). */
    public double alongM() {
        return along;
    }

    /** The dock depth used (m): the measured offset, or the estimate. */
    public double depthM() {
        return depth;
    }

    /** {@code DOCK_AXIS_OFFSET_M} was measured (above 0) when the dock started. */
    public boolean depthMeasured() {
        return measured;
    }

    public double noseRad() {
        return noseRad;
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
