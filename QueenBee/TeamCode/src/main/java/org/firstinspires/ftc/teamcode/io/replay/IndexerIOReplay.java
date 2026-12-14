package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.IndexerIO;
import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code IndexerIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Indexer} record; outputs recorded, never sent. */
public final class IndexerIOReplay extends LogBackedIO implements IndexerIO {
    public IndexerIOReplay(ReplayParts parts) {
        super(parts, "Indexer", "Indexer");
    }

    @Override
    public void updateInputs(IndexerInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(IndexerOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
