package org.firstinspires.ftc.teamcode.shot;

/** Air density and gravity at the event site. */
public final class AirSpec {
    public static final double G_STANDARD = 9.80665;

    public final double rhoKgM3;
    public final double gMps2;

    public AirSpec(double rhoKgM3, double gMps2) {
        this.rhoKgM3 = rhoKgM3;
        this.gMps2 = gMps2;
    }

    /** Standard-atmosphere pressure at the elevation, then the ideal gas law. */
    public static AirSpec fromEvent(double elevationM, double tempC, double gMps2) {
        double p = 101325.0 * StrictMath.pow(1.0 - 2.25577e-5 * elevationM, 5.25588);
        double rho = p / (287.05 * (tempC + 273.15));
        return new AirSpec(rho, gMps2);
    }

    public static AirSpec of(ShotParams p) {
        return fromEvent(p.eventElevationM, p.eventTempC, p.eventG);
    }

    /** 20 C, standard gravity. */
    public static AirSpec seaLevel() {
        return fromEvent(0.0, 20.0, G_STANDARD);
    }
}
