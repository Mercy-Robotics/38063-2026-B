package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/** The visor's three heights (one rigid frame on an Axon with feedback; concept-H.md 2.2). */
@PortedFrom("skeleton:logic/intake/VisorHeight.java")
public enum VisorHeight {
    /** Bottom edge z 3 to 118: the default, at 4 held, and for an opponent NECTAR. */
    CLOSED,
    /** Bottom edge z 80: a POLLEN passes with 9 mm, a NECTAR cannot (FLOWER loop, G408). */
    FLOWER,
    /** Bottom edge z 118: intaking. */
    OPEN
}
