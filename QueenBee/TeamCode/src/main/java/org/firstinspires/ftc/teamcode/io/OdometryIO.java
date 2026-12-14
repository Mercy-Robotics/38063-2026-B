package org.firstinspires.ftc.teamcode.io;

/**
 * goBILDA Pinpoint, CH I2C 3, two four-bar pods (ARCHITECTURE.md 6.2; LOCALIZATION.md 5, 6.6.1, 6.6.2). Request-only
 * surface: no method or output writes a position. Pedro's {@code PinpointLocalizer} is never constructed (its INIT zero
 * and 500 ms sleep, AUTO-SPIN C1).
 */
public interface OdometryIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(OdometryInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(OdometryOutputs out);
}
