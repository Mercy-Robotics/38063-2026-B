package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.BallType;

/** One piece's flight inputs (SI). Immutable. */
public final class BallSpec {
    /** POLLEN or OWN_NECTAR; an opponent NECTAR flies the same. */
    public final BallType type;
    public final double diameterM;
    public final double radiusM;
    public final double massKg;
    /** I / (m r^2). */
    public final double inertiaFactor;
    public final double cd;
    /** Signed multiplier on the CL(S) curve; 0 = no Magnus lift. */
    public final double clScale;
    /** Time constant (s); 0 = no decay. */
    public final double spinDecayTauS;
    public final double massSdKg;
    public final double diameterSdM;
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

    public static BallSpec of(BallType t, ShotParams p) {
        int i = pieceIndex(t);
        if (i < 0) {
            throw new IllegalArgumentException("BallSpec: no flight model for " + t);
        }
        double d = i == ShotParams.NECTAR ? FieldConfig.PIECE_NECTAR_DIAMETER_M : FieldConfig.PIECE_POLLEN_DIAMETER_M;
        return new BallSpec(i == ShotParams.NECTAR ? BallType.OWN_NECTAR : BallType.POLLEN, d, p.massKg(i),
                p.inertiaFactor(i), p.cd(i), p.clScale(i), p.spinDecayTauS, p.massSdKg(i), p.diameterSdM(i));
    }

    /** {@link ShotParams#POLLEN} or {@link ShotParams#NECTAR}; -1 for UNKNOWN or null. */
    public static int pieceIndex(BallType t) {
        if (t == BallType.POLLEN) {
            return ShotParams.POLLEN;
        }
        if (t != null && t.isNectar()) {
            return ShotParams.NECTAR;
        }
        return -1;
    }

    public int pieceIndex() {
        return pieceIndex(type);
    }

    public double inertiaKgM2() {
        return inertiaFactor * massKg * radiusM * radiusM;
    }

    /** Drag factor rho A / (2 m) (1/m). */
    public double k(AirSpec air) {
        return air.rhoKgM3 * areaM2 / (2.0 * massKg);
    }

    /** Gravity less buoyancy. */
    public double gEff(AirSpec air) {
        return air.gMps2 * (1.0 - air.rhoKgM3 * volumeM3 / massKg);
    }

    public double terminalSpeedMps(AirSpec air) {
        return Math.sqrt(2.0 * massKg * gEff(air) / (air.rhoKgM3 * cd * areaM2));
    }

    /** Magnus lift coefficient at a spin ratio. */
    public double cl(double spinRatio) {
        return clScale * clCurve(spinRatio);
    }

    /** A fit from baseball data. */
    public static double clCurve(double s) {
        return s < 0.1 ? 1.5 * s : 0.09 + 0.6 * s;
    }

    public BallSpec withAero(double cdNew, double clScaleNew) {
        return new BallSpec(type, diameterM, massKg, inertiaFactor, cdNew, clScaleNew, spinDecayTauS, massSdKg,
                diameterSdM);
    }

    public BallSpec withSpinDecay(double tauS) {
        return new BallSpec(type, diameterM, massKg, inertiaFactor, cd, clScale, tauS, massSdKg, diameterSdM);
    }
}
