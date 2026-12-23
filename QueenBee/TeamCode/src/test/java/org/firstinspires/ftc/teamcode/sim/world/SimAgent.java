package org.firstinspires.ftc.teamcode.sim.world;

/** One other robot on the sim field. Truth only: robot code sees just the sensors' view of it. */
public final class SimAgent {
    /** The manual's largest robot footprint is 18 in square; half of that. */
    public static final double MAX_HALF_SIDE_M = 0.2286;

    public final int id;
    public final boolean red;
    /** True for our partner, false for an opponent. */
    public final boolean partner;
    public double xM;
    public double yM;
    public double headingRad;
    public double vxMps;
    public double vyMps;
    public double omegaRadPerS;
    public double halfSideM = MAX_HALF_SIDE_M;
    /** Above 0: parked with the motors braked; it slides only when pushed harder than this friction (in g). */
    public double brakeG;
    public int held;
    /** The intake runs: an {@link Arena.Collector} policy may take balls. */
    boolean intakeOn;
    public AgentPolicy policy = AgentPolicy.STATIONARY;

    public SimAgent(int id, boolean red, boolean partner, double xM, double yM, double headingRad) {
        this.id = id;
        this.red = red;
        this.partner = partner;
        this.xM = xM;
        this.yM = yM;
        this.headingRad = headingRad;
    }
}
