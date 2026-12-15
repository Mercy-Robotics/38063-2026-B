package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/**
 * Aim: tracking and readiness (ARCHITECTURE.md 10.2 row AimMachine; M5-PLAN.md 4.1; SHOT-PHYSICS.md 9.3 step 5).
 * <ul>
 *   <li><b>STOWED</b>: no ball held and no SCORE asked (after {@code Aim.STOW_DELAY_S}); the turret holds where it is,
 *       the hood stows, the wheel idles.</li>
 *   <li><b>TRACKING</b>: only with a valid turret zero and a ball held (or SCORE asked). The turret is commanded on the
 *       <b>led track</b> {@code psiC - psiDotFF x tau}: the solver's release angle less the feedforward rate times the
 *       command-to-release time, so the turret reaches {@code psiC} at release while turning at {@code psiDotFF}. The
 *       hood, the wheel, and the lift advice come from the same {@link ShotSolution}.</li>
 *   <li><b>READY</b>: turret, hood, wheel, and lift are all inside their bands ({@code Turret.AIM_TOLERANCE_DEG},
 *       {@code Hood.TOLERANCE_DEG}, the piece's {@code Shooter.READY_BAND_*}, {@code Aim.LIFT_BAND_M}) for
 *       {@code Aim.READY_HOLD_S}.</li>
 *   <li><b>BLOCKED</b>: a ball held or SCORE asked but the zero is invalid, the re-home owns the turret, or the solver
 *       has no feasible solution.</li>
 * </ul>
 * <b>MANUAL and the hand shot</b> come first (M5-PLAN.md 4.1): the presets {@code Shot.PRESET_*} with the turret at
 * 0 deg; the MANUAL D-pad steps the wheel speed by {@link #presetStepFrac} per step, up to {@link #PRESET_STEPS} either
 * way [est; the {@code Shot.PRESET_STEP_FRAC} tunable]. A preset needs no hood feedback: with the map
 * unset the hood band counts as met on the command (G10). Pure, allocation-free.
 */
public final class AimMachine {
    /** The MANUAL preset ladder: this many steps either way. */
    public static final int PRESET_STEPS = 3;

    /** Inputs, filled by the superstructure each loop. */
    public static final class In {
        public double tS;
        public boolean zeroValid;
        public boolean rehomeOwnsTurret;
        /** A ball is held, or the count is unknown. */
        public boolean held;
        public boolean scoreAsked;
        /** MANUAL or the hand shot: the presets. */
        public boolean preset;
        public int presetStep;
        public boolean presetReset;
        public BallType piece = BallType.UNKNOWN;
        public ShotSolution sol;
        public double turretRad = Double.NaN;
        public double hoodRad = Double.NaN;
        public boolean hoodFeedbackValid;
        public double wheelRadPerS;
        public double liftM = Double.NaN;
        public boolean liftKnown;
    }

    // ------------------------------------------------------------------------------------------- tunables
    public double aimTolRad = Math.toRadians(2.0);
    public double hoodTolRad = Math.toRadians(1.0);
    public double readyBandPollen = 0.02;
    public double readyBandNectar = 0.03;
    public double liftBandM = 0.004;
    public double readyHoldS = 0.04;
    public double stowDelayS = 0.5;
    public double presetPollenWheel = 237.0;
    public double presetPollenHoodRad = Math.toRadians(55.0);
    public double presetNectarWheel = 246.0;
    public double presetNectarHoodRad = Math.toRadians(55.0);
    /** The longest tau accepted for the led track (s); a larger one is clamped. */
    public double maxTauS = 0.5;
    /** Wheel speed change per MANUAL preset step [est]. */
    public double presetStepFrac = 0.03;

    private static final String[] NAMES = {
            "Turret.AIM_TOLERANCE_DEG", "Hood.TOLERANCE_DEG", "Shooter.READY_BAND_POLLEN", "Shooter.READY_BAND_NECTAR",
            "Aim.LIFT_BAND_M", "Aim.READY_HOLD_S", "Aim.STOW_DELAY_S", "Shot.PRESET_POLLEN_WHEEL_RAD_PER_S",
            "Shot.PRESET_POLLEN_HOOD_DEG", "Shot.PRESET_NECTAR_WHEEL_RAD_PER_S", "Shot.PRESET_NECTAR_HOOD_DEG",
            "Shot.PRESET_STEP_FRAC"};

    private int[] slots;
    private SuperState.Aim state = SuperState.Aim.STOWED;
    private double lastWantS = Double.NEGATIVE_INFINITY;
    private double inBandSinceS = Double.NaN;
    private int presetIndex;
    private boolean have;
    private double turretCmdRad = Double.NaN;
    private double turretRateRadPerS;
    private double hoodCmdRad = Double.NaN;
    private double wheelCmdRadPerS;
    private boolean nectarBand;
    private double liftAdviceM = Double.NaN;
    private boolean turretBandOk;
    private boolean hoodBandOk;
    private boolean wheelBandOk;
    private boolean liftBandOk;

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        aimTolRad = Math.toRadians(Superstructure.read(v, slots[0], Math.toDegrees(aimTolRad)));
        hoodTolRad = Math.toRadians(Superstructure.read(v, slots[1], Math.toDegrees(hoodTolRad)));
        readyBandPollen = Superstructure.read(v, slots[2], readyBandPollen);
        readyBandNectar = Superstructure.read(v, slots[3], readyBandNectar);
        liftBandM = Superstructure.read(v, slots[4], liftBandM);
        readyHoldS = Superstructure.read(v, slots[5], readyHoldS);
        stowDelayS = Superstructure.read(v, slots[6], stowDelayS);
        presetPollenWheel = Superstructure.read(v, slots[7], presetPollenWheel);
        presetPollenHoodRad = Math.toRadians(Superstructure.read(v, slots[8], Math.toDegrees(presetPollenHoodRad)));
        presetNectarWheel = Superstructure.read(v, slots[9], presetNectarWheel);
        presetNectarHoodRad = Math.toRadians(Superstructure.read(v, slots[10], Math.toDegrees(presetNectarHoodRad)));
        presetStepFrac = Superstructure.read(v, slots[11], presetStepFrac);
    }

    /** A new OpMode. */
    public void reset() {
        state = SuperState.Aim.STOWED;
        lastWantS = Double.NEGATIVE_INFINITY;
        inBandSinceS = Double.NaN;
        presetIndex = 0;
        have = false;
    }

    /** The led track: the turret command now, so it reaches {@code psiC} at release turning at {@code psiDotFF}. */
    public static double ledTrack(double psiC, double psiDotFF, double tauS) {
        return psiC - psiDotFF * tauS;
    }

    public void update(In in) {
        if (in.presetReset) {
            presetIndex = 0;
        } else if (in.presetStep != 0) {
            presetIndex = Math.max(-PRESET_STEPS, Math.min(PRESET_STEPS, presetIndex + Integer.signum(in.presetStep)));
        }
        boolean want = in.held || in.scoreAsked;
        if (want) {
            lastWantS = in.tS;
        }
        have = false;
        nectarBand = in.piece.isNectar();
        if (!want) {
            inBandSinceS = Double.NaN;
            state = in.tS - lastWantS >= stowDelayS - 1e-9 ? SuperState.Aim.STOWED
                    : (state == SuperState.Aim.STOWED ? SuperState.Aim.STOWED : SuperState.Aim.TRACKING);
            // inside the stow delay the last setpoints stay (have stays false only once STOWED)
            have = state != SuperState.Aim.STOWED && !Double.isNaN(turretCmdRad);
            return;
        }
        if (!in.zeroValid || in.rehomeOwnsTurret) {
            block();
            return;
        }
        if (in.preset) {
            boolean nectar = in.piece.isNectar();
            turretCmdRad = 0.0;
            turretRateRadPerS = 0.0;
            hoodCmdRad = nectar ? presetNectarHoodRad : presetPollenHoodRad;
            double w = nectar ? presetNectarWheel : presetPollenWheel;
            wheelCmdRadPerS = w * (1.0 + presetStepFrac * presetIndex);
            liftAdviceM = Double.NaN;
        } else {
            ShotSolution s = in.sol;
            if (s == null || !s.feasible || !finite(s.turretRad) || !finite(s.hoodRad) || !finite(s.wheelRadPerS)) {
                block();
                return;
            }
            double tau = finite(s.releaseTimeS) ? Math.max(0.0, Math.min(maxTauS, s.releaseTimeS)) : 0.0;
            double rate = finite(s.turretRateRadPerS) ? s.turretRateRadPerS : 0.0;
            turretCmdRad = ledTrack(s.turretRad, rate, tau);
            turretRateRadPerS = rate;
            hoodCmdRad = s.hoodRad;
            wheelCmdRadPerS = s.wheelRadPerS;
            nectarBand = (s.piece != null && s.piece.isNectar()) || in.piece.isNectar();
            liftAdviceM = Double.NaN;
        }
        have = true;
        double band = nectarBand ? readyBandNectar : readyBandPollen;
        turretBandOk = finite(in.turretRad) && Math.abs(in.turretRad - turretCmdRad) <= aimTolRad;
        hoodBandOk = in.hoodFeedbackValid ? Math.abs(in.hoodRad - hoodCmdRad) <= hoodTolRad : in.preset;
        wheelBandOk = wheelCmdRadPerS > 0.0 && Math.abs(in.wheelRadPerS - wheelCmdRadPerS) <= band * wheelCmdRadPerS;
        liftBandOk = Double.isNaN(liftAdviceM) || (in.liftKnown && Math.abs(in.liftM - liftAdviceM) <= liftBandM);
        if (turretBandOk && hoodBandOk && wheelBandOk && liftBandOk) {
            if (Double.isNaN(inBandSinceS)) {
                inBandSinceS = in.tS;
            }
            state = in.tS - inBandSinceS >= readyHoldS - 1e-9 ? SuperState.Aim.READY : SuperState.Aim.TRACKING;
        } else {
            inBandSinceS = Double.NaN;
            state = SuperState.Aim.TRACKING;
        }
    }

    private void block() {
        state = SuperState.Aim.BLOCKED;
        inBandSinceS = Double.NaN;
        have = false;
        turretBandOk = hoodBandOk = wheelBandOk = liftBandOk = false;
    }

    private static boolean finite(double x) {
        return !Double.isNaN(x) && !Double.isInfinite(x);
    }

    public SuperState.Aim state() {
        return state;
    }

    public boolean ready() {
        return state == SuperState.Aim.READY;
    }

    /** The setpoints below are valid this loop (TRACKING or READY, or inside the stow delay). */
    public boolean hasSetpoints() {
        return have;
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

    public double liftAdviceM() {
        return liftAdviceM;
    }

    public int presetIndex() {
        return presetIndex;
    }

    public boolean turretInBand() {
        return turretBandOk;
    }

    public boolean hoodInBand() {
        return hoodBandOk;
    }

    public boolean wheelInBand() {
        return wheelBandOk;
    }

    public boolean liftInBand() {
        return liftBandOk;
    }
}
