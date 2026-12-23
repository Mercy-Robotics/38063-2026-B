package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.TimeZone;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.HubLogName;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.WpilogReader;

/** A log never overwrites another, and it carries its OpMode kind. */
public class HubLogFilesTest {
    private static final TimeZone UTC = TimeZone.getTimeZone("UTC");
    private static final long NOW = 1_797_345_125_000L; // 2026-12-15 14:32:05 UTC

    @Rule
    public final TemporaryFolder tmp = new TemporaryFolder();

    @Test
    public void aTakenNameIsNumberedAndNeverOverwritten() throws IOException {
        File dir = tmp.newFolder("logs");
        File first = HubLogFiles.freeName(dir, NOW, UTC, MatchInputs.Kind.TELEOP);
        assertEquals("qb-20261215-143205-teleop.wpilog", first.getName());
        Files.write(first.toPath(), new byte[] {7});
        assertEquals("qb-20261215-143205-teleop-2.wpilog",
                HubLogFiles.freeName(dir, NOW, UTC, MatchInputs.Kind.TELEOP).getName());
        for (int n = 2; n <= HubLogFiles.MAX_SUFFIX; n++) {
            Files.write(new File(dir, HubLogName.name(NOW, UTC, MatchInputs.Kind.TELEOP, n)).toPath(), new byte[] {7});
        }
        assertNull("every name taken: none", HubLogFiles.freeName(dir, NOW, UTC, MatchInputs.Kind.TELEOP));
        assertNull("so no log, rather than an overwrite",
                HubLogFiles.open(dir, NOW, UTC, MatchInputs.Kind.TELEOP, "test", (tag, line) -> { }));
        assertArrayEquals("the old log is untouched", new byte[] {7}, Files.readAllBytes(first.toPath()));
    }

    @Test
    public void aLogThatStopsSaysWhyOnTheRobotLog() throws Exception {
        File full = new File(tmp.newFolder("full").getPath()) {
            @Override
            public long getUsableSpace() {
                return 0L;
            }
        };
        List<String> lines = Collections.synchronizedList(new ArrayList<>());
        HubLogFiles.Opened o = HubLogFiles.open(full, NOW, UTC, MatchInputs.Kind.AUTO, "QB Auto",
                (tag, line) -> lines.add(tag + " " + line));
        o.log.stop();
        assertTrue(o.writer.awaitStop(5000L));
        assertTrue(o.writer.failed());
        assertEquals(Collections.singletonList("QB-LOG match log stopped: free space under 64 MB"), lines);
    }

    @Test
    public void anOpenedLogCarriesItsKindInTheHeader() throws Exception {
        File dir = tmp.newFolder("logs");
        HubLogFiles.Opened o = HubLogFiles.open(dir, NOW, UTC, MatchInputs.Kind.AUTO, "QB Auto",
                (tag, line) -> { });
        assertNotNull(o);
        assertEquals("qb-20261215-143205-auto.wpilog", o.file.getName());
        o.log.stop();
        assertTrue(o.writer.awaitStop(5000L));
        LogMetadata meta = LogMetadata.parse(WpilogReader.read(Files.readAllBytes(o.file.toPath())).extraHeader);
        assertEquals("auto", meta.kind);
        assertEquals("QB Auto", meta.mode);
        assertEquals(LogMetadata.World.ROBOT, meta.world);
    }
}
