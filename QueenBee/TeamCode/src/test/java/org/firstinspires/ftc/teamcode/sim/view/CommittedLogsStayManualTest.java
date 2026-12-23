package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/** Committed sim WPILOGs use the manual field model and hold no robot-CAD joint poses. */
public class CommittedLogsStayManualTest {
    @Test
    public void committedLogsAreManual() throws IOException {
        List<File> logs;
        try (Stream<Path> s = Files.walk(SimFiles.testResources().toPath())) {
            logs = s.filter(p -> p.toString().endsWith(".wpilog")).map(Path::toFile).collect(Collectors.toList());
        }
        assertFalse("the replay and Kinetic fixtures are there", logs.isEmpty());
        for (File f : logs) {
            IndependentWpilog log = new IndependentWpilog(Files.readAllBytes(f.toPath()));
            assertNull(f.getName(), log.entry("AScope/Components"));
            assertNull(f.getName(), log.entry(AScopeContract.COMPONENTS));
            IndependentWpilog.Entry meta = log.entry(SimRecorder.META);
            if (meta != null) {
                for (byte[] p : meta.payloads) {
                    String m = new String(p, StandardCharsets.UTF_8);
                    assertTrue(f.getName() + ": " + m, m.contains("\"fieldModel\":\"manual\"")
                            && m.contains("\"robotModel\":\"\""));
                }
            }
        }
    }
}
