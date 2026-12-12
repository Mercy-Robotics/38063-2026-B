package org.firstinspires.ftc.teamcode.queenbee.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import org.junit.Test;

/**
 * Rule 21: the code's names are the single source for the ports, the connector labels, the Driver Station configuration, and
 * docs/ports.md. Rule 20: no limit or zero switches. Rules 15 and 21: every module lead leaves through a labeled
 * disconnect named for its module or for the lead ({@link ModuleWiring}). The checked-in docs/ports.md and
 * robot-config/QueenBee.xml must equal what {@link PortDocs} builds from {@link HardwareNames#PORTS} (rewrite them with
 * {@code -PupdatePortDocs=true}).
 */
public class PortDocsTest {
    private static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertNotNull("project root (settings.gradle) not found", d);
        return d;
    }

    private static void checkFile(String relative, String expected) throws IOException {
        File f = new File(projectRoot(), relative);
        if (Boolean.parseBoolean(System.getProperty("queenbee.updatePortDocs", "false"))) {
            f.getParentFile().mkdirs();
            Files.write(f.toPath(), expected.getBytes(StandardCharsets.UTF_8));
        }
        assertTrue(relative + " is missing: run the unit tests with -PupdatePortDocs=true", f.isFile());
        String actual = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8).replace("\r\n", "\n");
        assertEquals(relative + " differs from HardwareNames.PORTS: run the unit tests with -PupdatePortDocs=true", expected,
                actual);
    }

    @Test
    public void portsDocMatchesTheCode() throws IOException {
        checkFile("docs/ports.md", PortDocs.markdown());
    }

    @Test
    public void robotConfigurationMatchesTheCode() throws IOException {
        checkFile("robot-config/QueenBee.xml", PortDocs.robotConfigXml());
    }

    @Test
    public void everyNameHasARowAndEveryRowHasAName() throws IllegalAccessException {
        Set<String> constants = new HashSet<>();
        for (Field f : HardwareNames.class.getDeclaredFields()) {
            int m = f.getModifiers();
            if (Modifier.isPublic(m) && Modifier.isStatic(m) && f.getType() == String.class) {
                constants.add((String) f.get(null));
            }
        }
        Set<String> rows = new HashSet<>();
        for (Port p : HardwareNames.PORTS) {
            rows.add(p.name);
            assertTrue(p.name + " is not a HardwareNames constant", constants.contains(p.name));
        }
        assertEquals(constants, rows);
    }

    @Test
    public void labelsAreTheConfigNamesAndUnique() {
        Set<String> labels = new HashSet<>();
        Set<String> ports = new HashSet<>();
        for (Port p : HardwareNames.PORTS) {
            if (p.leadRole.isEmpty() && p.hasLead()) {
                assertEquals(p.name, p.label());
            } else if (p.hasLead()) {
                assertTrue(p.label().startsWith(p.name + " ("));
            }
            if (p.hasLead()) {
                assertTrue("duplicate label " + p.label(), labels.add(p.label()));
            }
            assertTrue("two leads on " + p.port(), ports.add(p.port()));
        }
    }

    @Test
    public void everyConfigEntryHasOneMainLead() {
        Map<String, Integer> main = new HashMap<>();
        for (Port p : HardwareNames.PORTS) {
            if (p.leadRole.isEmpty()) {
                main.put(p.name, main.containsKey(p.name) ? main.get(p.name) + 1 : 1);
            }
        }
        for (Map.Entry<String, Integer> e : main.entrySet()) {
            assertEquals(e.getKey(), 1, (int) e.getValue());
        }
    }

    @Test
    public void noLimitOrZeroSwitches() {
        // Rule 20: the only digital input is the S2 break-beam (a ball sensor, not a mechanism switch).
        for (Port p : HardwareNames.PORTS) {
            if (p.kind == Port.Kind.DIGITAL && !p.powerOnly) {
                assertEquals(HardwareNames.S2_BEAM, p.name);
            }
            assertFalse(p.name, p.name.toLowerCase().contains("s4") || p.name.toLowerCase().contains("zero")
                    || p.name.toLowerCase().contains("limit"));
        }
        assertTrue(PortDocs.spares().contains("CH digital 0-1 (whole connector)"));
    }

    @Test
    public void everyModuleLeadLeavesThroughALabeledDisconnect() {
        // Rules 15 and 21 on the real plan: no problems at all.
        assertEquals(new ArrayList<String>(), ModuleWiring.problems(HardwareNames.PORTS));
        List<String> turret = PortDocs.disconnects().get("QB-TURRET");
        assertTrue(turret.contains("turretA") && turret.contains("turretB") && turret.contains("frontLeft (enc: turret)"));
    }

    @Test
    public void driveMotorsLeaveThroughDisconnectsLabeledWithTheirNames() {
        // The CAD's drive_left module carries a latched JST VH labeled "frontLeft"; every drive motor gets the same.
        String[] motors = {HardwareNames.FRONT_LEFT_MOTOR, HardwareNames.BACK_LEFT_MOTOR, HardwareNames.FRONT_RIGHT_MOTOR,
                HardwareNames.BACK_RIGHT_MOTOR};
        int found = 0;
        for (Port p : HardwareNames.PORTS) {
            for (String m : motors) {
                if (p.name.equals(m) && p.kind == Port.Kind.MOTOR) {
                    found++;
                    assertFalse(m + " is a chassis lead", ModuleWiring.isChassis(p.module));
                    assertTrue(m + " module " + p.module, p.module.startsWith("DRIVE_"));
                    assertEquals(m + " disconnect label", m, p.disconnect);
                    assertEquals(Collections.singletonList(m), PortDocs.disconnects().get(m));
                }
            }
        }
        assertEquals(4, found);
        assertEquals(HardwareNames.DRIVE_LEFT, ModuleWiring.moduleOf(HardwareNames.PORTS, "frontLeft"));
        assertEquals(HardwareNames.DRIVE_RIGHT, ModuleWiring.moduleOf(HardwareNames.PORTS, "backRight"));
    }

    @Test
    public void onlyChassisLeadsPlugStraightIn() {
        for (Port p : HardwareNames.PORTS) {
            assertEquals(p.label() + " in " + p.module, ModuleWiring.isChassis(p.module), p.disconnect.isEmpty());
        }
        assertFalse(HardwareNames.CHASSIS_MODULES.contains(HardwareNames.DRIVE_LEFT));
        assertFalse(HardwareNames.CHASSIS_MODULES.contains(HardwareNames.DRIVE_RIGHT));
    }

    private static Port lead(String name, String module, String disconnect) {
        return new Port(name, HardwareNames.GOBILDA_MOTOR, Port.Hub.EH, Port.Kind.MOTOR, 0, "test", "test", module, disconnect,
                "", false, "");
    }

    private static void assertFails(String why, Port... plan) {
        List<String> problems = ModuleWiring.problems(plan);
        assertFalse(why + ": the check passed a broken plan", problems.isEmpty());
    }

    @Test
    public void aModuleWithoutALabeledDisconnectFails() {
        // The audit's case: drive motors marked NO_DISCONNECT ("the leads plug straight into the hubs").
        assertFails("drive motor with no disconnect", lead("frontLeft", HardwareNames.DRIVE_LEFT, HardwareNames.NO_DISCONNECT));
        assertFails("module lead with no disconnect", lead("lift", "LIFT", ""));
        // A disconnect whose label is not a code name (rule 21).
        assertFails("unlabeled-by-code disconnect", lead("frontLeft", HardwareNames.DRIVE_LEFT, "JST VH"));
        assertFails("another module's disconnect", lead("lift", "LIFT", "QB-TURRET"));
        // Two leads through one per-lead disconnect, and a module mixing its shared disconnect with per-lead ones.
        assertFails("shared per-lead disconnect", lead("frontLeft", HardwareNames.DRIVE_LEFT, "frontLeft"),
                new Port("frontLeft", null, Port.Hub.CH, Port.Kind.ENCODER, 0, "test", "test", HardwareNames.DRIVE_LEFT,
                        "frontLeft", "enc", false, ""));
        assertFails("mixed layouts", lead("lift", "LIFT", "QB-LIFT"), lead("intake", "LIFT", "intake"));
        // A chassis lead must not claim a disconnect, and every lead needs a module.
        assertFails("chassis lead with a disconnect", lead("led", HardwareNames.ELECTRONICS, "led"));
        assertFails("no module", lead("lift", "", "QB-LIFT"));
        // The good layouts pass.
        assertEquals(new ArrayList<String>(), ModuleWiring.problems(new Port[]{
                lead("frontLeft", HardwareNames.DRIVE_LEFT, "frontLeft"), lead("backLeft", HardwareNames.DRIVE_LEFT, "backLeft"),
                lead("lift", "LIFT", "QB-LIFT"), lead("led", HardwareNames.ELECTRONICS, HardwareNames.NO_DISCONNECT)}));
    }

    @Test
    public void sharedAnalogConnectorCarriesBothNames() {
        for (Port p : HardwareNames.PORTS) {
            if (p.name.equals(HardwareNames.VISOR_FEEDBACK)) {
                assertEquals("CH analog 0-1", p.connector());
                assertEquals("s3Laser + visorFeedback", PortDocs.hubLabel(p));
            }
            if (p.name.equals(HardwareNames.HOOD_FEEDBACK)) {
                assertEquals("CH analog 2-3", p.connector());
                assertEquals("hoodFeedback + wallLeft", PortDocs.hubLabel(p));
            }
            if (p.name.equals(HardwareNames.FLOWER_SWING_FEEDBACK)) {
                assertEquals("flowerSwingFeedback + wallRight", PortDocs.hubLabel(p));
            }
            if (p.name.equals(HardwareNames.FLOWER_BOLT_FEEDBACK)) {
                assertEquals("flowerBoltFeedback + wallRear", PortDocs.hubLabel(p));
            }
        }
    }

    @Test
    public void fourWallSensorsAreChassisSensorsLabeledByTheirNames() {
        // Decision 14: all four sides. Three analog channels were free, so the front is a REV 2m on the spare I2C bus.
        String[] names = {HardwareNames.WALL_FRONT, HardwareNames.WALL_LEFT, HardwareNames.WALL_RIGHT, HardwareNames.WALL_REAR};
        int found = 0;
        for (Port p : HardwareNames.PORTS) {
            for (String n : names) {
                if (p.name.equals(n)) {
                    found++;
                    assertEquals(HardwareNames.SENSING, p.module);
                    assertEquals(HardwareNames.NO_DISCONNECT, p.disconnect);
                    assertEquals(n, p.label());
                }
            }
            if (p.name.equals(HardwareNames.WALL_FRONT)) {
                assertEquals(Port.Kind.I2C, p.kind);
                assertEquals("REV_VL53L0X_RANGE_SENSOR", p.xmlTag);
            }
        }
        assertEquals(4, found);
        // Every analog channel is now used.
        for (String spare : PortDocs.spares()) {
            assertFalse(spare, spare.contains("analog"));
        }
    }

    @Test
    public void theLimelightRidesTheTurretWithTheShooterModule() {
        for (Port p : HardwareNames.PORTS) {
            if (p.name.equals(HardwareNames.LIMELIGHT)) {
                assertEquals("SHOOTER", p.module);
                assertEquals("QB-SHOOTER", p.disconnect);
                assertEquals(Port.Kind.USB, p.kind);
            }
        }
    }
}
