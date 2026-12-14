package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.WebcamIO;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code WebcamIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Webcam} record; outputs recorded, never sent. */
public final class WebcamIOReplay extends LogBackedIO implements WebcamIO {
    public WebcamIOReplay(ReplayParts parts) {
        super(parts, "Webcam", "Webcam");
    }

    @Override
    public void updateInputs(WebcamInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(WebcamOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
