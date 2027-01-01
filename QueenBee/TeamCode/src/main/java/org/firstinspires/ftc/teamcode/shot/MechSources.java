package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The mechanism state {@code Robot} copies from the superstructure for {@code ShotStep}. The defaults are unknown,
 * which refuses.
 */
public final class MechSources {
    /** The superstructure runs and fills the fields below. */
    public boolean wired;

    public boolean ballStaged;
    /** The head ball's piece; UNKNOWN when untyped or empty. */
    public BallType piece = BallType.UNKNOWN;
    public boolean gateKnown;
    public double gatePhaseRad;
    public double gateRateRadPerS;
    public boolean gateFault;
    public boolean liftKnown;
    public double liftM;
    public double liftSpeedMps;
    public boolean liftMoving;
    /** The scoring spot a planned drive is on its way to. */
    public boolean ahead;
    public double aheadXM;
    public double aheadYM;
    public double aheadHeadingRad;
    public boolean turretZeroValid;
    /** Turret angle at raw count 0 (rad). */
    public double turretZeroRad;
    public boolean hoodFeedbackValid;
    public double hoodRad;
    public double hoodRateRadPerS;
    public boolean holdFire;
    /** AUTO stays {@link FireMode#AUTO}. */
    public FireMode fireMode = FireMode.AUTO_SCORE;
    /** Last loop's fire events. */
    public boolean feedWindowOpen;
    public int ballsAboard = 1;
    public boolean ballFired;
    public BallType firedPiece = BallType.UNKNOWN;
    public double firedTimeS;
}
