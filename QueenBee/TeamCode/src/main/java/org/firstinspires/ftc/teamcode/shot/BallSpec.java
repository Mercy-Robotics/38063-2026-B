package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * One piece's flight model inputs (SHOT-PHYSICS.md 4.1, 4.2): diameter, mass, inertia factor, drag coefficient, Magnus
 * lift scale (ships at 0), spin decay, and the spreads. Immutable. The diameters are the manual's (9.8) through
 * {@code FieldConfig.PIECE_*_DIAMETER_M} until P1 measures them; the masses are [est] third-party listings until P1. The
 * squeeze table and the bounce coefficients of 4.1 belong to the truth sim (SIM) and are not here.
 */
public final class BallSpec {
    /** POLLEN, or NECTAR (OWN_NECTAR and OPPONENT_NECTAR fly the same). */
    public final BallType type;
    public final double diameterM;
    public final double radiusM;
    public final double massKg;
    /** I = inertiaFactor m r^2. */
    public final double inertiaFactor;
    public final double cd;
    /** Signed multiplier on the CL(S) curve (4.4). */
    public final double clScale;
    /** Spin decay time constant (s); 0 = no decay. */
    public final double spinDecayTauS;
    public final double massSdKg;
    public final double diameterSdM;
    /** Frontal area and volume. */
    public final double areaM2;
    public final double volumeM3;

    public BallSpec(BallType type, double diameterM, double massKg, double inertiaFactor, double cd, double clScale,
                    double spinDecayTauS, double massSdKg, double diameterSdM) {
        this.type = type;
        this.diameterM = diameterM;
        this.radiusM = 0.5 * diameterM;
        this.massKg = massKg;
        this.inertiaFactor = inertiaFactor;
        this.cd = cd;
        this.clScale = clScale;
        this.spinDecayTauS = spinDecayTauS;
        this.massSdKg = massSdKg;
        this.diameterSdM = diameterSdM;
        this.areaM2 = Math.PI * radiusM * radiusM;
        this.volumeM3 = 4.0 / 3.0 * Math.PI * radiusM * radiusM * radiusM;
    }

    /** The piece's spec from the tunables (POLLEN, or NECTAR for either NECTAR type; UNKNOWN is refused). */
    public static BallSpec of(BallType t, ShotParams p) {
        int i = pieceIndex(t);
        if (i < 0) {
            throw new IllegalArgumentException("BallSpec: no flight model for " + t);
        }
        double d = i == ShotParams.NECTAR ? FieldConfig.PIECE_NECTAR_DIAMETER_M : FieldConfig.PIECE_POLLEN_DIAMETER_M;
        return new BallSpec(i == ShotParams.NECTAR ? BallType.OWN_NECTAR : BallType.POLLEN, d, p.massKg(i),
                p.inertiaFactor(i), p.cd(i), p.clScale(i), p.spinDecayTauS, p.massSdKg(i), p.diameterSdM(i));
    }

    /** {@link ShotParams#POLLEN} or {@link ShotParams#NECTAR} for a ball type; -1 for UNKNOWN or null. */
    public static int pieceIndex(BallType t) {
        if (t == BallType.POLLEN) {
            return ShotParams.POLLEN;
        }
        if (t != null && t.isNectar()) {
            return ShotParams.NECTAR;
        }
        return -1;
    }

    /** {@link ShotParams#POLLEN} or {@link ShotParams#NECTAR}. */
    public int pieceIndex() {
        return pieceIndex(type);
    }

    /** I_b (kg m^2). */
    public double inertiaKgM2() {
        return inertiaFactor * massKg * radiusM * radiusM;
    }

    /** k = rho A / (2 m) (1/m). */
    public double k(AirSpec air) {
        return air.rhoKgM3 * areaM2 / (2.0 * massKg);
    }

    /** g (1 - rho V / m): gravity less buoyancy. */
    public double gEff(AirSpec air) {
        return air.gMps2 * (1.0 - air.rhoKgM3 * volumeM3 / massKg);
    }

    /** Terminal speed sqrt(2 m g_eff / (rho Cd A)) (m/s). */
    public double terminalSpeedMps(AirSpec air) {
        return Math.sqrt(2.0 * massKg * gEff(air) / (air.rhoKgM3 * cd * areaM2));
    }

    /** The Magnus lift coefficient CL(S) = clScale f(S), f = 1.5 S under 0.1, else 0.09 + 0.6 S (4.4). */
    public double cl(double spinRatio) {
        return clScale * clCurve(spinRatio);
    }

    /** The baseball fit f(S) of 4.4. */
    public static double clCurve(double s) {
        return s < 0.1 ? 1.5 * s : 0.09 + 0.6 * s;
    }

    /** A copy with another drag coefficient and lift scale (tests and the sensitivity tables). */
    public BallSpec withAero(double cdNew, double clScaleNew) {
        return new BallSpec(type, diameterM, massKg, inertiaFactor, cdNew, clScaleNew, spinDecayTauS, massSdKg,
                diameterSdM);
    }

    /** A copy with another spin decay time. */
    public BallSpec withSpinDecay(double tauS) {
        return new BallSpec(type, diameterM, massKg, inertiaFactor, cd, clScale, tauS, massSdKg, diameterSdM);
    }
}
