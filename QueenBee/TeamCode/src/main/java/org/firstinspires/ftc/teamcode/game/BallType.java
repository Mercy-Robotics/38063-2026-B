package org.firstinspires.ftc.teamcode.game;

public enum BallType {
    /** Yellow, 71.1 mm. */
    POLLEN,
    /** Our alliance's NECTAR, 91.4 mm. */
    OWN_NECTAR,
    /** Never CONTROL it (G408). */
    OPPONENT_NECTAR,
    /** Hue unclear. Counts as a ball; fires on the POLLEN table. */
    UNKNOWN;

    public boolean isNectar() {
        return this == OWN_NECTAR || this == OPPONENT_NECTAR;
    }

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
