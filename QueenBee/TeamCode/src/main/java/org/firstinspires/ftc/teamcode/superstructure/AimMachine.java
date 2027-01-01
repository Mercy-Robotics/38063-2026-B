package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/**
 * Aim: tracking and readiness. BLOCKED means a shot is wanted but the zero is invalid, the re-home owns the turret, or
 * the solver has no solution. MANUAL and the hand shot use the presets with the turret at 0 deg.
 */
public final class AimMachine {
    /** The MANUAL preset ladder goes this many steps either way. */
    public static final int PRESET_STEPS = 3;

    public static final class In {
        public double tS;
        public boolean zeroValid;
        public boolean rehomeOwnsTurret;
        /** Or the count is unknown. */
        public boolean held;
        public boolean scoreAsked;
        /** Keep the turret on the HIVE with no shot to make. */
        public boolean track;
        public double omegaRadPerS;
        public double robotSpeedMps;
        /** MANUAL or the hand shot. */
        public boolean preset;
        public int presetStep;
        public boolean presetReset;
        public BallType piece = BallType.UNKNOWN;
        public ShotSolution sol;
        /** The shot from the spot the robot is on its way to. */
        public ShotSolution ahead;
        public double turretRad = Double.NaN;
        /** The turn still to go to the planned spot's heading; NaN = none, or not soon. */
        public double aheadTurnRad = Double.NaN;
        /** The robot brakes to the planned spot. */
        public boolean stopping;
        /** A ball is on its way out: it was let go for {@link #sol}. */
        public boolean feeding;
        public double hoodRad = Double.NaN;
        public boolean hoodFeedbackValid;
        public double wheelRadPerS;
    }

    public double aimTolRad = Math.toRadians(2.0);
    public double hoodTolRad = Math.toRadians(1.0);
    public double readyBandPollen = 0.02;
    public double readyBandNectar = 0.03;
    public double readyHoldS = 0.04;
    /** The fire gate's moving-shot speed limit (m/s). */
    public double maxShotSpeedMps = 0.8;
    /** Shots while rolling go below this speed; faster, the robot is still on its way (m/s). */
    private static final double ROLL_MPS = 0.45;
    private static final double STILL_MPS = 0.03;
    private static final double TURRET_LIMIT_RAD = QbConfig.Turret.SOFT_LIMIT_RAD;
    public double stowDelayS = 0.5;
    public double presetPollenWheel = 237.0;
    public double presetPollenHoodRad = Math.toRadians(60.0);
    public double presetNectarWheel = 246.0;
    public double presetNectarHoodRad = Math.toRadians(60.0);
    /** The longest time to release the led track accepts (s). */
    public double maxTauS = 0.5;
    /** Wheel speed change per preset step. */
    public double presetStepFrac = 0.03;

    private static final String[] NAMES = {
            "Shooter.READY_BAND_POLLEN", "Shooter.READY_BAND_NECTAR", "Shot.PRESET_POLLEN_WHEEL_RAD_PER_S",
            "Shot.PRESET_HOOD_DEG", "Shot.PRESET_NECTAR_WHEEL_RAD_PER_S"};

    private final Tunables tunables = new Tunables(NAMES);
    private SuperState.Aim state = SuperState.Aim.STOWED;
    private double lastWantS = Double.NEGATIVE_INFINITY;
    private double inBandSinceS = Double.NaN;
    private int presetIndex;
    private boolean have;
    private boolean haveTurret;
    private double turretCmdRad = Double.NaN;
    private double turretRateRadPerS;
    private double hoodCmdRad = Double.NaN;
    private double wheelCmdRadPerS;
    private boolean spin;
    private boolean nectarBand;
    private boolean hoodBandOk;
    private boolean wheelBandOk;

    public void fill(TuningView v) {
        if (!tunables.use(v)) {
            return;
        }
        readyBandPollen = tunables.get(0, readyBandPollen);
        readyBandNectar = tunables.get(1, readyBandNectar);
        presetPollenWheel = tunables.get(2, presetPollenWheel);
        presetPollenHoodRad = Math.toRadians(tunables.get(3, Math.toDegrees(presetPollenHoodRad)));
        presetNectarWheel = tunables.get(4, presetNectarWheel);
        presetNectarHoodRad = Math.toRadians(tunables.get(3, Math.toDegrees(presetNectarHoodRad)));
    }

    public void reset() {
        state = SuperState.Aim.STOWED;
        lastWantS = Double.NEGATIVE_INFINITY;
        inBandSinceS = Double.NaN;
        presetIndex = 0;
        have = false;
    }

    /** The turret command now, so that it reaches {@code psiC} at release while turning at {@code psiDotFF}. */
    public static double ledTrack(double psiC, double psiDotFF, double tauS) {
        return psiC - psiDotFF * tauS;
    }

    public void update(In in) {
        if (in.presetReset) {
            presetIndex = 0;
        } else if (in.presetStep != 0) {
            presetIndex = Math.max(-PRESET_STEPS, Math.min(PRESET_STEPS, presetIndex + Integer.signum(in.presetStep)));
        }
        spin = false;
        decide(in);
        haveTurret = have;
        boolean fast = in.robotSpeedMps > maxShotSpeedMps;
        boolean atStop = forTheStop(in);
        // too fast for a shot: face the HIVE, not the large lead of a shot that cannot be taken
        if ((!have || fast || atStop) && in.track && in.zeroValid && !in.rehomeOwnsTurret && !in.preset && in.sol != null
                && Double.isFinite(in.sol.trackRad)) {
            // close to the planned spot: the angle the shot there needs, so the turret is there before the robot
            double there = atStop ? in.ahead.turretRad + in.aheadTurnRad : Double.NaN;
            turretCmdRad = Math.abs(there) <= TURRET_LIMIT_RAD ? there : in.sol.trackRad;
            turretRateRadPerS = Double.isFinite(in.omegaRadPerS) ? -in.omegaRadPerS : 0.0;
            haveTurret = true;
        }
    }

    private void decide(In in) {
        boolean want = in.held || in.scoreAsked;
        if (want) {
            lastWantS = in.tS;
        }
        have = false;
        hoodBandOk = false;
        nectarBand = in.piece.isNectar();
        if (!want) {
            inBandSinceS = Double.NaN;
            if (state != SuperState.Aim.STOWED) {
                state = in.tS - lastWantS >= stowDelayS - 1e-9 ? SuperState.Aim.STOWED : SuperState.Aim.TRACKING;
            }
            // inside the stow delay the last setpoints stay
            have = state != SuperState.Aim.STOWED && !Double.isNaN(turretCmdRad);
            return;
        }
        if (!in.zeroValid || in.rehomeOwnsTurret) {
            block();
            return;
        }
        if (in.preset) {
            turretCmdRad = 0.0;
            turretRateRadPerS = 0.0;
            hoodCmdRad = nectarBand ? presetNectarHoodRad : presetPollenHoodRad;
            double w = nectarBand ? presetNectarWheel : presetPollenWheel;
            wheelCmdRadPerS = w * (1.0 + presetStepFrac * presetIndex);
        } else {
            ShotSolution s = in.sol;
            if (s == null || !s.feasible || !Double.isFinite(s.turretRad) || !Double.isFinite(s.hoodRad) || !Double.isFinite(s.wheelRadPerS)) {
                block();
                if (ahead(in)) {
                    wheelCmdRadPerS = in.ahead.wheelRadPerS;
                    hoodCmdRad = in.ahead.hoodRad;
                    spin = true;
                } else if (s != null && s.wheelRadPerS > 0.0 && Double.isFinite(s.hoodRad)) {
                    // no shot from here yet: keep the last shot's wheel speed and hood, so the next place can fire at once
                    wheelCmdRadPerS = s.wheelRadPerS;
                    hoodCmdRad = s.hoodRad;
                    spin = true;
                } else {
                    spin = in.held && wheelCmdRadPerS > 0.0; // with a ball aboard the wheel never runs down
                }
                return;
            }
            // releaseTimeS is on the loop clock
            double tau = Double.isFinite(s.releaseTimeS) ? Math.max(0.0, Math.min(maxTauS, s.releaseTimeS - in.tS)) : 0.0;
            double rate = Double.isFinite(s.turretRateRadPerS) ? s.turretRateRadPerS : 0.0;
            turretCmdRad = ledTrack(s.turretRad, rate, tau);
            turretRateRadPerS = rate;
            hoodCmdRad = s.hoodRad;
            wheelCmdRadPerS = s.wheelRadPerS;
            if (in.robotSpeedMps > maxShotSpeedMps && ahead(in) || forTheStop(in)) {
                hoodCmdRad = in.ahead.hoodRad; // no shot from here at this speed
                wheelCmdRadPerS = in.ahead.wheelRadPerS;
            }
            nectarBand = (s.piece != null && s.piece.isNectar()) || in.piece.isNectar();
        }
        have = true;
        double band = nectarBand ? readyBandNectar : readyBandPollen;
        boolean turretBandOk = Double.isFinite(in.turretRad) && Math.abs(in.turretRad - turretCmdRad) <= aimTolRad;
        // with no feedback a preset trusts the hood command; a solved shot is never READY
        hoodBandOk = in.hoodFeedbackValid ? Math.abs(in.hoodRad - hoodCmdRad) <= hoodTolRad : in.preset;
        wheelBandOk = wheelCmdRadPerS > 0.0 && Math.abs(in.wheelRadPerS - wheelCmdRadPerS) <= band * wheelCmdRadPerS;
        // the hold is for the servos to settle; a wheel back at speed is ready at once
        if (turretBandOk && hoodBandOk) {
            if (Double.isNaN(inBandSinceS)) {
                inBandSinceS = in.tS;
            }
            state = wheelBandOk && in.tS - inBandSinceS >= readyHoldS - 1e-9 ? SuperState.Aim.READY : SuperState.Aim.TRACKING;
        } else {
            inBandSinceS = Double.NaN;
            state = SuperState.Aim.TRACKING;
        }
    }

    /**
     * Aim for the planned spot, at rest: while too fast for a shot, and through the braking. The lead for a speed that is
     * going away swings the turret off and back.
     */
    private static boolean forTheStop(In in) {
        return PRE_AIM && !in.feeding && ahead(in) && !Double.isNaN(in.aheadTurnRad)
                && Math.abs(in.ahead.turretRad + in.aheadTurnRad) <= TURRET_LIMIT_RAD
                && (in.robotSpeedMps > ROLL_MPS || in.stopping && in.robotSpeedMps > STILL_MPS);
    }

    private static final boolean PRE_AIM = !"false".equals(System.getProperty("preAim"));
    private static boolean ahead(In in) {
        return in.ahead != null && in.ahead.feasible && in.ahead.wheelRadPerS > 0.0 && Double.isFinite(in.ahead.hoodRad);
    }

    private void block() {
        state = SuperState.Aim.BLOCKED;
        inBandSinceS = Double.NaN;
        have = false;
    }

    public SuperState.Aim state() {
        return state;
    }

    public boolean ready() {
        return state == SuperState.Aim.READY;
    }

    /** The setpoints below are valid this loop. */
    public boolean hasSetpoints() {
        return have;
    }

    /** The wheel and hood setpoints are valid: also with no shot yet, while balls are aboard. */
    public boolean hasShooterSetpoints() {
        return have || spin;
    }

    /** The turret setpoint alone: also with no shot, while the turret tracks the HIVE. */
    public boolean hasTurretSetpoint() {
        return haveTurret;
    }

    public double turretCmdRad() {
        return turretCmdRad;
    }

    public double turretRateRadPerS() {
        return turretRateRadPerS;
    }

    public double hoodCmdRad() {
        return hoodCmdRad;
    }

    public double wheelCmdRadPerS() {
        return wheelCmdRadPerS;
    }

    public boolean nectarBand() {
        return nectarBand;
    }

    public int presetIndex() {
        return presetIndex;
    }

    public boolean hoodInBand() {
        return hoodBandOk;
    }
}
