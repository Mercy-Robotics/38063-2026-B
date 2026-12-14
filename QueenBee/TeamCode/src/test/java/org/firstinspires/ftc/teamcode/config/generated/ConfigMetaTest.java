package org.firstinspires.ftc.teamcode.config.generated;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.HashSet;
import java.util.Set;

import org.junit.Test;

/** QbConfig.Meta: the config hash, the placeholder and record tables, statuses, and the geometry stamps. */
public class ConfigMetaTest {
    @Test
    public void configHashIsSixteenHexDigits() {
        assertTrue(QbConfig.Meta.CONFIG_HASH, QbConfig.Meta.CONFIG_HASH.matches("[0-9a-f]{16}"));
    }

    @Test
    public void stampsAreEightHexDigits() {
        for (String s : new String[] {QbConfig.Meta.STAMP_GATE_PHASE, QbConfig.Meta.STAMP_HOOD_MAP,
                QbConfig.Meta.STAMP_RELEASE_OFFSETS, QbConfig.Meta.STAMP_SHOVEL_POSITIONS,
                QbConfig.Meta.STAMP_TURRET_ZERO, QbConfig.Meta.STAMP_VISOR_POSITIONS}) {
            assertTrue(s, s.matches("[0-9a-f]{8}"));
        }
    }

    @Test
    public void placeholderCountEqualsThePlaceholderTable() {
        Set<String> keys = new HashSet<>();
        for (int i = 0; i < QbConfig.Meta.RECORD_COUNT; i++) {
            keys.add(QbConfig.Meta.recordKey(i));
        }
        assertEquals(QbConfig.Meta.RECORD_COUNT, keys.size());
        for (int i = 0; i < QbConfig.Meta.PLACEHOLDER_COUNT; i++) {
            String k = QbConfig.Meta.placeholderKey(i);
            assertTrue(k, keys.contains(k) || k.startsWith("port."));
        }
        try {
            QbConfig.Meta.placeholderKey(QbConfig.Meta.PLACEHOLDER_COUNT);
            fail("the placeholder table is longer than PLACEHOLDER_COUNT");
        } catch (ArrayIndexOutOfBoundsException expected) {
            // the table ends at PLACEHOLDER_COUNT
        }
        try {
            QbConfig.Meta.recordKey(QbConfig.Meta.RECORD_COUNT);
            fail("the record table is longer than RECORD_COUNT");
        } catch (ArrayIndexOutOfBoundsException expected) {
            // the table ends at RECORD_COUNT
        }
    }

    @Test
    public void everyStatusIsAKnownOneAndConflictsAreCounted() {
        int conflicts = 0;
        for (int i = 0; i < QbConfig.Meta.RECORD_COUNT; i++) {
            QbConfig.Status s = QbConfig.Status.valueOf(QbConfig.Meta.recordStatus(i));
            if (s == QbConfig.Status.CONFLICT) {
                assertEquals(QbConfig.Meta.recordKey(i), QbConfig.Meta.conflictKey(conflicts));
                conflicts++;
            }
        }
        assertEquals(QbConfig.Meta.CONFLICT_COUNT, conflicts);
        for (int i = 0; i < Ports.COUNT; i++) {
            QbConfig.Status.valueOf(Ports.status(i));
        }
    }

    @Test
    public void anApprovedCadHasNoPlaceholders() {
        if (QbConfig.Meta.CAD_APPROVED) {
            assertEquals(0, QbConfig.Meta.PLACEHOLDER_COUNT);
        } else {
            assertTrue("before approval the placeholders are listed", QbConfig.Meta.PLACEHOLDER_COUNT > 0);
        }
        assertTrue("design frozen needs CAD approval", !QbConfig.Meta.DESIGN_FROZEN || QbConfig.Meta.CAD_APPROVED);
    }
}
