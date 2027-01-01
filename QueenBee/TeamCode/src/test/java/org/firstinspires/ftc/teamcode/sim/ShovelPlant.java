package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * FLOWER-side shovel (full-width bail on front-corner pivots); numbers are provisional [VERIFY SHOVEL-v2]. Alpha 0
 * = INSERT, 180 = STOW, both hard stops. One Axon drives it through a slip hub; gravity is zero at over-center, and
 * a limp bail moves only if gravity or a hit beats the friction.
 */
public final class ShovelPlant {
    // ---- poses [VERIFY SHOVEL-v2]
    /** STOW: lugs on the pads. [VERIFY SHOVEL-v2] */
    public static final double STOW_ALPHA_DEG = 180.0;
    /** GATE: the mouth closed (replaces the visor). [VERIFY SHOVEL-v2] */
    public static final double GATE_ALPHA_DEG = 29.0;
    /** INSERT: the shoes on the tile. [VERIFY SHOVEL-v2] */
    public static final double INSERT_ALPHA_DEG = 0.0;
    /** The servo position that is really on the STOW contact: any value off the robot's 0.95 placeholder (GUESS 0.90 to 0.96). */
    public static final double STOW_SERVO_POS = 0.93;
    /** Shaft degrees per servo degree (24T-20T-20T). */
    public static final double SHAFT_PER_SERVO = 1.2;
    // ---- servo [est, VERIFY SHOVEL-v2]
    /** Servo output rate, deg/s (a full stow or deploy in about 0.45 s) [est]. */
    public static final double SERVO_RATE_DEG_PER_S = 400.0;
    /** Servo lag, s [est]. */
    public static final double SERVO_LAG_S = 0.04;
    /** Shaft torque at the SPM's 3 A cap, N m [VERIFY SHOVEL-v2]. */
    public static final double TAU_MAX_NM = 1.46;
    /** Position-loop stiffness at the shaft, N m per servo degree [est]. */
    public static final double KP_NM_PER_DEG = 0.32;
    public static final double SLIP_NOMINAL_NM = 1.40;
    // ---- gravity and back-drive [est, VERIFY SHOVEL-v2]
    /** Largest gravity torque, N m (CG horizontal). [VERIFY SHOVEL-v2] */
    public static final double TAU_GRAVITY_NM = 0.26;
    /** Over-center angle: gravity is zero here (about 9.7 deg short of STOW). [VERIFY SHOVEL-v2] */
    public static final double OVER_CENTER_DEG = 170.32;
    /** A limp Axon's back-drive friction at the shaft, N m [est]. */
    public static final double LIMP_HOLD_NM = 0.06;
    /** Viscous back-drive damping, N m per deg/s [est]. */
    public static final double DAMPING_NM_PER_DEG_S = 0.0022;
    // ---- feedback [est, VERIFY SHOVEL-v2]
    /** Feedback volts over the servo's command range. */
    public static final double FEEDBACK_FULL_V = 3.3;
    public static final double FEEDBACK_NOISE_V = 0.01;
    /** Skew of a second pivot's reading (an options-only second channel). */
    public static final double SECOND_PIVOT_SKEW_V = 0.01;

    final int channels;
    /** The servo map as installed. */
    final double stowServoPos;
    final double servoSign;
    final double servoDegPerUnit;
    /** The position command (servo units), landing at its write time. */
    final SimCommand position = new SimCommand(0.0);
    /** A command was ever sent (an unpowered servo stays where it is). */
    boolean commanded;
    /** PWM on (false = limp, no signal: {@code ShovelOutputs.pwmEnabled}). */
    boolean pwmOn = true;
    /** The hub's slip torque this seed, N m. */
    final double slipNm;
    private final SimNoise noise;

    /** Servo output, deg from the STOW contact (the feedback reads it). */
    double servoDeg;
    private double laggedDeg;
    /** Accumulated hub slip, servo deg (0 until the hub slips). */
    double slipDeg;
    /** Bail angle, deg. */
    double alphaDeg = STOW_ALPHA_DEG;
    /** Bail rate, deg/s. */
    double alphaRateDegPerS;
    /** The bail sits on a hard stop: -1 INSERT shoes, +1 STOW pads, 0 neither. */
    int onStop = 1;
    /** Times the hub slipped (steps with slip). */
    long slipSteps;
    /** An outside torque on the bail, N m (+ toward STOW), and the time it has left. */
    private double hitNm;
    private double hitLeftS;
    final double[] feedbackV = new double[2];

    /** Nominal slip; no extra random draws. */
    ShovelPlant(SimNoise noise, int channels) {
        this(noise, channels, SLIP_NOMINAL_NM);
    }

    /** A plant with a given slip torque (tests, and the ball world's per-seed draw from its own stream). */
    ShovelPlant(SimNoise noise, int channels, double slipNm) {
        this.noise = noise;
        this.channels = Math.max(1, Math.min(2, channels));
        this.slipNm = slipNm;
        this.stowServoPos = mapStowPos();
        this.servoSign = mapSign();
        this.servoDegPerUnit = mapDegPerUnit();
    }

    private static double mapStowPos() {
        return STOW_SERVO_POS;
    }

    private static double mapSign() {
        return Shovel.SERVO_SIGN < 0 ? -1.0 : 1.0;
    }

    private static double mapDegPerUnit() {
        return Shovel.SERVO_DEG_PER_UNIT;
    }

    /** A free-standing plant for tests outside this package (seeded noise, one channel, a given slip torque). */
    public static ShovelPlant forTest(long seed, double slipNm) {
        return new ShovelPlant(new SimNoise(new java.util.SplittableRandom(seed)), 1, slipNm);
    }

    // ---- test and ball-world access (the robot never reads these)

    /** Bail angle, deg (0 INSERT, 180 STOW). */
    public double alphaDeg() {
        return alphaDeg;
    }

    /** Servo output, deg from the STOW contact. */
    public double servoDeg() {
        return servoDeg;
    }

    /** Hub slip so far, servo deg. */
    public double slipDeg() {
        return slipDeg;
    }

    /** Channel 0 feedback, V. */
    public double feedbackV() {
        return feedbackV[0];
    }

    /** -1 on the INSERT shoes, +1 on the STOW pads, 0 between. */
    public int onStop() {
        return onStop;
    }

    /** True while PWM is on and a command was sent. */
    public boolean powered() {
        return commanded && pwmOn;
    }

    /** Sends a position (servo units) now (tests; the sim IO schedules through {@link #position}). */
    public void command(double units) {
        commanded = true;
        position.value = units;
    }

    /** PWM on or off now (tests; the sim IO sets it at its write). */
    public void pwm(boolean on) {
        pwmOn = on;
    }

    /** An outside torque on the bail for {@code seconds} (N m, + toward STOW): a hit, or a hand. */
    public void hit(double torqueNm, double seconds) {
        hitNm = torqueNm;
        hitLeftS = seconds;
    }

    /** Servo command that puts the bail at {@code alphaDeg} with no slip. */
    public static double unitsFor(double alphaDeg) {
        return mapStowPos() + mapSign() * (STOW_ALPHA_DEG - alphaDeg) / SHAFT_PER_SERVO / mapDegPerUnit();
    }

    /** Feedback volts at a servo angle (deg from the STOW contact), by the tuning's servo map now. */
    public static double voltsAtServo(double servoDeg) {
        return FEEDBACK_FULL_V * (mapStowPos() + mapSign() * servoDeg / mapDegPerUnit());
    }

    /** Servo degrees from the STOW contact at a position (units), by this plant's map. */
    private double servoDegAt(double units) {
        return (units - stowServoPos) * servoSign * servoDegPerUnit;
    }

    /** Gravity torque at {@code alpha}, N m (+ toward STOW). */
    public static double gravityNm(double alphaDeg) {
        return -TAU_GRAVITY_NM * StrictMath.cos(StrictMath.toRadians(alphaDeg - (OVER_CENTER_DEG - 90.0)));
    }

    /** One physics step of {@code h} seconds. */
    public void step(double h) {
        double ext = hitLeftS > 0.0 ? hitNm : 0.0;
        if (hitLeftS > 0.0) {
            hitLeftS -= h;
        }
        double tauLoad = gravityNm(alphaDeg) + ext;          // + toward STOW (alpha up)
        if (commanded && pwmOn) {
            stepPowered(h, tauLoad);
        } else {
            stepLimp(h, tauLoad);
        }
        feedbackV[0] = FEEDBACK_FULL_V * (stowServoPos + servoSign * servoDeg / servoDegPerUnit)
                + noise.gaussian(FEEDBACK_NOISE_V);
        feedbackV[1] = channels == 2 ? feedbackV[0] + SECOND_PIVOT_SKEW_V : 0.0;
    }

    private void stepPowered(double h, double tauLoad) {
        double target = servoDegAt(Math.max(0.0, Math.min(1.0, position.value)));
        laggedDeg += (target - laggedDeg) * h / (SERVO_LAG_S + h);
        double maxStep = SERVO_RATE_DEG_PER_S * h;
        servoDeg += Math.max(-maxStep, Math.min(maxStep, laggedDeg - servoDeg));
        // Where the shaft wants to be through the hub, and what holds it there.
        double want = STOW_ALPHA_DEG - SHAFT_PER_SERVO * (servoDeg - slipDeg);
        double capacity = Math.min(TAU_MAX_NM, slipNm);
        double prev = alphaDeg;
        if (Math.abs(tauLoad) > capacity) {
            // An outside torque beats the hub: the shaft moves with it and the hub slips.
            double rate = Math.signum(tauLoad) * (Math.abs(tauLoad) - capacity) / DAMPING_NM_PER_DEG_S;
            alphaDeg = clampStops(alphaDeg + rate * h);
            slipDeg = servoDeg - (STOW_ALPHA_DEG - alphaDeg) / SHAFT_PER_SERVO;
            slipSteps++;
        } else if (want < INSERT_ALPHA_DEG || want > STOW_ALPHA_DEG) {
            // Driving past a stop: the stop holds the bail; the servo's torque there slips the hub when over the limit.
            double stop = want < INSERT_ALPHA_DEG ? INSERT_ALPHA_DEG : STOW_ALPHA_DEG;
            double overDeg = Math.abs(want - stop) / SHAFT_PER_SERVO;    // servo degrees past the stop
            double torque = Math.min(TAU_MAX_NM, KP_NM_PER_DEG * overDeg);
            alphaDeg = stop;
            if (torque > slipNm) {
                double holdOver = slipNm / KP_NM_PER_DEG;               // the overshoot the hub keeps
                double sign = want < INSERT_ALPHA_DEG ? 1.0 : -1.0;     // slip grows when driving toward INSERT
                slipDeg += sign * (overDeg - holdOver);
                slipSteps++;
            }
        } else {
            alphaDeg = want;
        }
        alphaRateDegPerS = (alphaDeg - prev) / h;
        updateStop();
    }

    private void stepLimp(double h, double tauLoad) {
        double prev = alphaDeg;
        if (Math.abs(tauLoad) > LIMP_HOLD_NM) {
            double rate = Math.signum(tauLoad) * (Math.abs(tauLoad) - LIMP_HOLD_NM) / DAMPING_NM_PER_DEG_S;
            double next = clampStops(alphaDeg + rate * h);
            if (next != alphaDeg) {
                alphaDeg = next;
                // The limp servo is back-driven through the hub.
                servoDeg = (STOW_ALPHA_DEG - alphaDeg) / SHAFT_PER_SERVO + slipDeg;
                laggedDeg = servoDeg;
            }
        }
        alphaRateDegPerS = (alphaDeg - prev) / h;
        updateStop();
    }

    private static double clampStops(double a) {
        return Math.max(INSERT_ALPHA_DEG, Math.min(STOW_ALPHA_DEG, a));
    }

    private void updateStop() {
        onStop = alphaDeg <= INSERT_ALPHA_DEG ? -1 : alphaDeg >= STOW_ALPHA_DEG ? 1 : 0;
    }

    /** Folded state for {@code SimWorld.stateHash}: servo angle in radians, 0 at STOW. */
    double hashAngleRad() {
        return StrictMath.toRadians(servoDeg);
    }
}
