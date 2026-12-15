package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The M4 "unknown" shot sources the superstructure fills from M5 on (M5-PLAN.md 7 step 2, G8, G9): the staged ball and
 * its piece, the gate crank, the lift, the turret and hood readings, the driver's hold fire and fire mode, and last
 * loop's fire events. {@code Robot} copies them from {@code SuperState} (last loop's step 9) and {@code Requests} (this
 * loop's step 7) before step 8, so the shot package never names the superstructure. While {@link #wired} is false
 * (no superstructure: the M4 tests, the AUTO skeleton) every source stays unknown and fails closed, as in M4.
 * Plain fields, allocation-free.
 */
public final class MechSources {
    /** The superstructure runs and fills the fields below. */
    public boolean wired;

    public boolean ballStaged;
    /** The head ball's piece (UNKNOWN when untyped or empty). */
    public BallType piece = BallType.UNKNOWN;
    public boolean gateKnown;
    public double gatePhaseRad;
    public double gateRateRadPerS;
    public boolean gateFault;
    public boolean liftKnown;
    public double liftM;
    public double liftSpeedMps;
    public boolean liftMoving;
    public boolean turretZeroValid;
    /** Turret angle at raw count 0 (rad). */
    public double turretZeroRad;
    public boolean hoodFeedbackValid;
    public double hoodRad;
    public double hoodRateRadPerS;
    /** The driver's hold-fire (D-pad left) this loop. */
    public boolean holdFire;
    /** This loop's fire mode (TeleOp; AUTO stays {@link FireMode#AUTO}). */
    public FireMode fireMode = FireMode.AUTO_SCORE;
    /** Last loop's fire events (applied one loop later, G8). */
    public boolean feedWindowOpen;
    public boolean ballFired;
    public BallType firedPiece = BallType.UNKNOWN;
    public double firedTimeS;
}
