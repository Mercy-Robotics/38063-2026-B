package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.teleop.DriverIntent;

/** Gamepad 2's intent hints in the AUTONOMOUS TeleOp mode; each lives for a fixed time after its tap. */
public final class IntentHints {
    private double partnerFaceUntilS = Double.NEGATIVE_INFINITY;
    private double defenderUntilS = Double.NEGATIVE_INFINITY;

    /** {@code events}: this loop's {@code DriverIntent.HINT_*} bits. */
    public void update(int events, double tS, double lifeS) {
        if ((events & DriverIntent.HINT_PARTNER_FACE) != 0) {
            partnerFaceUntilS = tS + lifeS;
        }
        if ((events & DriverIntent.HINT_DEFENDER) != 0) {
            defenderUntilS = tS + lifeS;
        }
    }

    /** The partner shoots at our up CELL's face: the middle score spot is claimed. */
    public boolean partnerFace(double tS) {
        return tS < partnerFaceUntilS;
    }

    /** A defender is on us. */
    public boolean defender(double tS) {
        return tS < defenderUntilS;
    }
}
