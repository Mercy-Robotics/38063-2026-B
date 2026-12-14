package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/** TeleOp modes (proposal/controls.json). The mode picks what LT, RT, and the D-pad do. */
@PortedFrom(value = "skeleton:logic/control/Mode.java", retireIn = "M5")
public enum Mode {
    /** HIVE scoring: GARDEN, floor, and spilled balls. Default at PLAY. 1 rumble blip. */
    POLLEN('P', 1),
    /** Own NECTAR from the LOADING ZONE and spills. 2 blips. */
    NECTAR('N', 2),
    /** At our FLOWER: pull the 4 bottom POLLEN out. 3 blips. */
    FLOWER('F', 3),
    /** Fallback: turret locked forward, aim with the chassis. One long rumble. */
    MANUAL('M', 0);

    public final char letter;
    /** Rumble blips on entry (0 = one long rumble). */
    public final int blips;

    Mode(char letter, int blips) {
        this.letter = letter;
        this.blips = blips;
    }
}
