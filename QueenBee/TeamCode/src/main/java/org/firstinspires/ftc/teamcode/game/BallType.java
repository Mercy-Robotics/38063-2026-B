package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/** What S1 (or the webcam) says a ball is. POLLEN is yellow; NECTAR is red or blue (one per alliance). */
@PortedFrom("skeleton:logic/game/BallType.java")
public enum BallType {
    /** Yellow, 71.1 mm. */
    POLLEN,
    /** Our alliance's NECTAR, 91.4 mm. */
    OWN_NECTAR,
    /** The other alliance's NECTAR: never CONTROL it (G408). */
    OPPONENT_NECTAR,
    /** Hue unclear. Counts as a ball; fires on the POLLEN table. */
    UNKNOWN;

    /** True for NECTAR of either color (bigger ball: NECTAR shot table, wider fire band, recovery wait). */
    public boolean isNectar() {
        return this == OWN_NECTAR || this == OPPONENT_NECTAR;
    }

    /** One letter for Driver Station lines and mix names: P, N, X (opponent), ?. */
    public char letter() {
        switch (this) {
            case POLLEN:
                return 'P';
            case OWN_NECTAR:
                return 'N';
            case OPPONENT_NECTAR:
                return 'X';
            default:
                return '?';
        }
    }
}
