package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.18 {@code LogMetadataTest}: the header holds build hash, Kinetic pin, config hash, surface hashes, route
 * hashes, alliance, mode, and seed (plus world, OpMode kind, timing mode, and the format version), and reads back
 * unchanged.
 */
public class LogMetadataTest {
    @Test
    public void everyHeaderKeyIsPresentAndReadsBack() {
        LogMetadata m = LogMetadata.builder().buildHash("abc123").alliance("RED").world(LogMetadata.World.SIM)
                .mode("drive-square").kind("teleop").timing("CHARGED").seed(-42L).surfaceHashes("").routeHashes("")
                .build();
        String json = m.toJson();
        Map<String, String> flat = LogMetadata.parseFlat(json);
        for (int k = 0; k < LogMetadata.keyCount(); k++) {
            String key = LogMetadata.key(k);
            assertTrue("header has " + key + ": " + json, flat.containsKey(key));
        }
        assertEquals("queenbee", flat.get("source"));
        assertEquals(Integer.toString(LogMetadata.FORMAT_VERSION), flat.get("format"));
        LogMetadata back = LogMetadata.parse(json);
        assertEquals("abc123", back.buildHash);
        assertEquals(LogMetadata.KINETIC_PIN, back.kineticPin);
        assertEquals(QbConfig.Meta.CONFIG_HASH, back.configHash);
        assertEquals("", back.surfaceHashes);
        assertEquals("", back.routeHashes);
        assertEquals("RED", back.alliance);
        assertEquals(LogMetadata.World.SIM, back.world);
        assertEquals("drive-square", back.mode);
        assertEquals("teleop", back.kind);
        assertEquals("CHARGED", back.timing);
        assertEquals(-42L, back.seed);
    }

    @Test
    public void textIsEscaped() {
        LogMetadata m = LogMetadata.builder().mode("a\"b\\c\nd").build();
        assertEquals("a\"b\\c\nd", LogMetadata.parse(m.toJson()).mode);
    }

    @Test
    public void kineticPinMatchesThePinFile() throws Exception {
        File pin = new File(LogTestFiles.projectRoot(), "kinetic.pin");
        String commit = null;
        for (String line : LogTestFiles.readText(pin).split("\\r?\\n")) {
            if (line.startsWith("commit=")) {
                commit = line.substring("commit=".length()).trim();
            }
        }
        assertEquals("LogMetadata.KINETIC_PIN must name the kinetic.pin commit (update it at every re-pin)", commit,
                LogMetadata.KINETIC_PIN);
    }

    @Test
    public void theHeaderIsTheWpilogExtraHeader() throws Exception {
        LogMetadata m = LogMetadata.builder().seed(7).build();
        WpilogWriter w = WpilogWriter.growable();
        w.header(m.toJson());
        WpilogReader.Log log = WpilogReader.read(w.toBytes());
        assertEquals(7L, LogMetadata.parse(log.extraHeader).seed);
    }
}
