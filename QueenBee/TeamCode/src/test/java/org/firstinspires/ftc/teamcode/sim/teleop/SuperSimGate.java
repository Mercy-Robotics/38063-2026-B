package org.firstinspires.ftc.teamcode.sim.teleop;

/**
 * The switch for the M5 match sim gates (M5-PLAN.md 1.2): the seeded TeleOp and superstructure match tests call
 * {@code Assume.assumeTrue(SuperSimGate.WIRED)}. CORE phase B wired the request source, the superstructure, and the
 * TeleOp drive into {@code Robot}, so the gate is open and the tests run with {@link SimCalibration} (the bench values a
 * robot has before its first match). Tests that still fail carry an explicit {@code @Ignore} with their known cause
 * (docs/m5/M5-REPORT.md, Review fixes), so a skip is never a silent one. Unit tests of single machines and plants do
 * not use it.
 */
public final class SuperSimGate {
    private SuperSimGate() {
    }

    /** CORE phase B has wired the superstructure and the TeleOp drive into {@code Robot}. */
    public static final boolean WIRED = true;
}
