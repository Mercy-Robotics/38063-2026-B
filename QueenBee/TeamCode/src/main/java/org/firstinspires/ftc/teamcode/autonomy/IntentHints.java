package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.teleop.DriverIntent;

/**
 * Gamepad 2's intent hints in the AUTONOMOUS TeleOp mode (AUTONOMY.md 9, decision AU-2), each alive for
 * {@code Autonomy.HINT_LIFE_S} after its tap: the partner is going to its FLOWER (that FLOWER is claimed), the partner
 * is shooting at our up CELL's face (the middle spot is claimed), a defender is on us (the nearest opponent is a hard
 * keep-out for the planner), a FLOWER was pulled (the FLOWER nearest us is skipped). Legal in TeleOp only: AUTO reads
 * no gamepad (G-rules on driver input in AUTO). The world model is read-only to lane C, so the hints live here and the
 * planner reads them; lane B may fold them into the world. Pure, allocation-free.
 */
public final class IntentHints {
    private double partnerFlowerUntilS = Double.NEGATIVE_INFINITY;
    private double partnerFaceUntilS = Double.NEGATIVE_INFINITY;
    private double defenderUntilS = Double.NEGATIVE_INFINITY;
    private double flowerTakenUntilS = Double.NEGATIVE_INFINITY;
    private int flowerTaken = -1;
    private long taps;

    /** This loop's taps ({@code DriverIntent.HINT_*} bits) at {@code tS}, alive for {@code lifeS}. */
    public void update(int events, double tS, double lifeS, int nearestFlower) {
        if (events == 0) {
            return;
        }
        double until = tS + Math.max(0.0, lifeS);
        if ((events & DriverIntent.HINT_PARTNER_FLOWER) != 0) {
            partnerFlowerUntilS = until;
            taps++;
        }
        if ((events & DriverIntent.HINT_PARTNER_FACE) != 0) {
            partnerFaceUntilS = until;
            taps++;
        }
        if ((events & DriverIntent.HINT_DEFENDER) != 0) {
            defenderUntilS = until;
            taps++;
        }
        if ((events & DriverIntent.HINT_FLOWER_TAKEN) != 0) {
            flowerTakenUntilS = until;
            flowerTaken = nearestFlower;
            taps++;
        }
    }

    /** The partner claims its FLOWER (our rear FLOWER, world index 1). */
    public boolean partnerFlower(double tS) {
        return tS < partnerFlowerUntilS;
    }

    /** The partner shoots at our up CELL's face: the middle score spot is claimed. */
    public boolean partnerFace(double tS) {
        return tS < partnerFaceUntilS;
    }

    /** A defender is on us. */
    public boolean defender(double tS) {
        return tS < defenderUntilS;
    }

    /** The FLOWER (world index) marked pulled, or -1. */
    public int flowerTaken(double tS) {
        return tS < flowerTakenUntilS ? flowerTaken : -1;
    }

    public long taps() {
        return taps;
    }

    public void reset() {
        partnerFlowerUntilS = Double.NEGATIVE_INFINITY;
        partnerFaceUntilS = Double.NEGATIVE_INFINITY;
        defenderUntilS = Double.NEGATIVE_INFINITY;
        flowerTakenUntilS = Double.NEGATIVE_INFINITY;
        flowerTaken = -1;
    }
}
