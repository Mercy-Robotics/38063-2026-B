package org.firstinspires.ftc.teamcode.shot;

/**
 * The event air and gravity (SHOT-PHYSICS.md 6.4): density from the site elevation and temperature, and local gravity.
 * Immutable; a surface input (a change means a new surface).
 */
public final class AirSpec {
    /** Standard gravity (m/s^2). */
    public static final double G_STANDARD = 9.80665;

    public final double rhoKgM3;
    public final double gMps2;
    /** The event values it came from (NaN when built from a density directly). */
    public final double elevationM;
    public final double tempC;

    public AirSpec(double rhoKgM3, double gMps2) {
        this(rhoKgM3, gMps2, Double.NaN, Double.NaN);
    }

    private AirSpec(double rhoKgM3, double gMps2, double elevationM, double tempC) {
        this.rhoKgM3 = rhoKgM3;
        this.gMps2 = gMps2;
        this.elevationM = elevationM;
        this.tempC = tempC;
    }

    /**
     * {@code p = 101325 (1 - 2.25577e-5 elevationM)^5.25588}, {@code rho = p / (287.05 (tempC + 273.15))}: sea level at
     * 20 C gives about 1.2 kg/m^3.
     */
    public static AirSpec fromEvent(double elevationM, double tempC, double gMps2) {
        double p = 101325.0 * StrictMath.pow(1.0 - 2.25577e-5 * elevationM, 5.25588);
        double rho = p / (287.05 * (tempC + 273.15));
        return new AirSpec(rho, gMps2, elevationM, tempC);
    }

    /** The event air of the committed tunables in {@code p}. */
    public static AirSpec of(ShotParams p) {
        return fromEvent(p.eventElevationM, p.eventTempC, p.eventG);
    }

    /** Sea level, 20 C, standard gravity (the worked tables of SHOT-PHYSICS.md). */
    public static AirSpec seaLevel() {
        return fromEvent(0.0, 20.0, G_STANDARD);
    }
}
