package org.firstinspires.ftc.teamcode.config.generated;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

import javax.xml.parsers.DocumentBuilderFactory;

import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;

/**
 * The generated port table (Ports) against the generated robot configuration (robot-config/QueenBee.xml, check C10),
 * port uniqueness (I11), and the intents of the retired PortDocsTest (M0-PLAN.md 4.6): one row per configured device,
 * unique names, no limit or zero switches (hard stops only), module leads through labeled disconnects (rules 15 and
 * 21), four wall sensors, and the Limelight riding the turret with the shooter module.
 */
public class PortsTest {
    private static final String[] CHASSIS = {"ELECTRONICS", "SENSING"};

    private static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertNotNull("project root (settings.gradle) not found", d);
        return d;
    }

    /** "CH|EH name" -> "type port" for every device element in the XML. */
    private static Map<String, String> xmlDevices() throws Exception {
        File f = new File(projectRoot(), "robot-config/QueenBee.xml");
        Document doc = DocumentBuilderFactory.newInstance().newDocumentBuilder().parse(f);
        Map<String, String> out = new HashMap<>();
        NodeList modules = doc.getElementsByTagName("LynxModule");
        for (int m = 0; m < modules.getLength(); m++) {
            Element mod = (Element) modules.item(m);
            String hub = "173".equals(mod.getAttribute("port")) ? "CH" : "EH";
            if (!"173".equals(mod.getAttribute("port"))) {
                assertEquals("Expansion Hub address", "2", mod.getAttribute("port"));
            }
            NodeList kids = mod.getChildNodes();
            for (int k = 0; k < kids.getLength(); k++) {
                Node n = kids.item(k);
                if (n.getNodeType() != Node.ELEMENT_NODE) {
                    continue;
                }
                Element e = (Element) n;
                String port = e.hasAttribute("bus") ? e.getAttribute("bus") : e.getAttribute("port");
                String key = hub + " " + e.getAttribute("name");
                assertFalse("duplicate XML entry " + key, out.containsKey(key));
                out.put(key, e.getTagName() + " " + port);
            }
        }
        return out;
    }

    @Test
    public void xmlMatchesPorts() throws Exception {
        Map<String, String> xml = xmlDevices();
        int configured = 0;
        for (int i = 0; i < Ports.COUNT; i++) {
            if (!Ports.configured(i) || Ports.kind(i) == Ports.Kind.USB) {
                continue;
            }
            configured++;
            String key = Ports.hub(i) + " " + Ports.name(i);
            assertTrue(key + " is missing from QueenBee.xml", xml.containsKey(key));
            assertEquals(key, Ports.xmlType(i) + " " + Ports.port(i), xml.get(key));
        }
        assertEquals("QueenBee.xml has entries that Ports does not", configured, xml.size());
    }

    @Test
    public void xmlCarriesTheConfigHash() throws IOException {
        String text = new String(Files.readAllBytes(new File(projectRoot(), "robot-config/QueenBee.xml").toPath()),
                StandardCharsets.UTF_8);
        assertTrue(text.contains("CONFIG_HASH " + QbConfig.Meta.CONFIG_HASH));
    }

    @Test
    public void everyPortIsUsedOnce() {
        Set<String> used = new HashSet<>();
        for (int i = 0; i < Ports.COUNT; i++) {
            for (int p = Ports.port(i); p <= Ports.portHigh(i); p++) {
                String slot = Ports.hub(i) + " " + Ports.kind(i) + " " + p;
                assertTrue(slot + " used twice (" + Ports.cable(i) + ")", used.add(slot));
            }
        }
    }

    @Test
    public void portsStayInsideTheHubLimits() {
        Map<Ports.Kind, Integer> limit = new HashMap<>();
        limit.put(Ports.Kind.MOTOR, 4);
        limit.put(Ports.Kind.ENCODER, 4);
        limit.put(Ports.Kind.SERVO, 6);
        limit.put(Ports.Kind.ANALOG, 4);
        limit.put(Ports.Kind.DIGITAL, 8);
        limit.put(Ports.Kind.I2C, 4);
        limit.put(Ports.Kind.USB, 4);
        for (int i = 0; i < Ports.COUNT; i++) {
            assertTrue(Ports.cable(i), Ports.port(i) >= 0 && Ports.portHigh(i) < limit.get(Ports.kind(i)));
        }
    }

    @Test
    public void namesAreUniqueWithOneMainLeadPerDevice() {
        Set<String> names = new HashSet<>();
        for (int i = 0; i < Ports.COUNT; i++) {
            if (Ports.configured(i)) {
                assertTrue("configuration name used twice: " + Ports.name(i), names.add(Ports.name(i)));
            }
        }
        for (int i = 0; i < Ports.COUNT; i++) {
            if (!Ports.configured(i) && !Ports.role(i).equals("power only")) {
                assertTrue(Ports.cable(i) + " is a second lead of a device with no main lead",
                        names.contains(Ports.name(i)));
            }
        }
    }

    @Test
    public void noLimitOrZeroSwitches() {
        for (int i = 0; i < Ports.COUNT; i++) {
            String n = Ports.name(i).toLowerCase(Locale.ROOT);
            assertFalse(n, n.contains("limit") || n.contains("switch") || n.contains("zero"));
            assertFalse(Ports.xmlType(i), Ports.xmlType(i).toLowerCase(Locale.ROOT).contains("touch"));
        }
    }

    private static boolean chassis(String module) {
        for (String c : CHASSIS) {
            if (c.equals(module)) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void moduleLeadsLeaveThroughLabeledDisconnects() {
        for (int i = 0; i < Ports.COUNT; i++) {
            String module = Ports.module(i);
            String disc = Ports.disconnect(i);
            if (chassis(module)) {
                assertEquals(Ports.cable(i) + " is a chassis lead and plugs straight in", "", disc);
                continue;
            }
            assertFalse(Ports.cable(i) + " in " + module + " has no disconnect", disc.isEmpty());
            assertTrue(Ports.cable(i) + " passes " + disc,
                    disc.equals("QB-" + module) || disc.equals(Ports.name(i)));
        }
    }

    @Test
    public void driveMotorsLeaveThroughDisconnectsLabeledWithTheirNames() {
        String[] drive = {Ports.FRONT_LEFT, Ports.BACK_LEFT, Ports.FRONT_RIGHT, Ports.BACK_RIGHT};
        for (String d : drive) {
            boolean found = false;
            for (int i = 0; i < Ports.COUNT; i++) {
                if (Ports.configured(i) && Ports.name(i).equals(d)) {
                    assertEquals(d, Ports.disconnect(i));
                    assertEquals(Ports.Kind.MOTOR, Ports.kind(i));
                    found = true;
                }
            }
            assertTrue(d, found);
        }
    }

    private static int row(String name) {
        for (int i = 0; i < Ports.COUNT; i++) {
            if (Ports.configured(i) && Ports.name(i).equals(name)) {
                return i;
            }
        }
        throw new AssertionError("no configured row for " + name);
    }

    @Test
    public void fourWallSensorsAreChassisSensors() {
        for (String w : new String[] {Ports.WALL_FRONT, Ports.WALL_LEFT, Ports.WALL_RIGHT, Ports.WALL_REAR}) {
            int i = row(w);
            assertEquals(w, "SENSING", Ports.module(i));
            assertEquals(w, "", Ports.disconnect(i));
        }
    }

    @Test
    public void theLimelightRidesTheTurretWithTheShooterModule() {
        int i = row(Ports.LIMELIGHT);
        assertEquals(Ports.Kind.USB, Ports.kind(i));
        assertEquals("SHOOTER", Ports.module(i));
        assertEquals("QB-SHOOTER", Ports.disconnect(i));
        assertEquals("W-LL-USB", Ports.cable(i));
    }

    @Test
    public void theTurretEncoderIsReadThroughFrontLeft() {
        assertEquals(Ports.FRONT_LEFT, Ports.TURRET_ENCODER_MOTOR);
        boolean found = false;
        for (int i = 0; i < Ports.COUNT; i++) {
            if (Ports.role(i).equals("enc: turret")) {
                assertEquals(Ports.FRONT_LEFT, Ports.name(i));
                assertEquals(Ports.Kind.ENCODER, Ports.kind(i));
                assertEquals("TURRET", Ports.module(i));
                found = true;
            }
        }
        assertTrue(found);
    }

    @Test
    public void thePinpointIsAloneOnControlHubBusThree() {
        // AUTO-SPIN.md 6.2: never on bus 0, which carries the hub IMU; alone on its bus.
        int p = row(Ports.PINPOINT);
        assertEquals(Ports.Hub.CH, Ports.hub(p));
        assertEquals(Ports.Kind.I2C, Ports.kind(p));
        assertEquals(3, Ports.port(p));
        assertEquals(0, Ports.port(row(Ports.IMU)));
        for (int i = 0; i < Ports.COUNT; i++) {
            if (i != p && Ports.hub(i) == Ports.Hub.CH && Ports.kind(i) == Ports.Kind.I2C) {
                assertTrue(Ports.name(i) + " shares the Pinpoint bus", Ports.port(i) != 3);
            }
        }
    }

    @Test
    public void driveMotorsAndThePinpointStayOnTheControlHub() {
        // AUTO-SPIN.md 6.2: an Expansion Hub dropout must not split the drive or lose the pose.
        for (String n : new String[] {Ports.FRONT_LEFT, Ports.BACK_LEFT, Ports.FRONT_RIGHT, Ports.BACK_RIGHT,
                Ports.PINPOINT}) {
            assertEquals(n, Ports.Hub.CH, Ports.hub(row(n)));
        }
    }

    @Test
    public void theGateIsAContinuousRotationServo() {
        assertEquals("ContinuousRotationServo", Ports.xmlType(row(Ports.GATE)));
    }

    @Test
    public void theShovelLeadsAreFlowerOnlyAndWaitForTheV2Spec() {
        for (String n : new String[] {Ports.SHOVEL, Ports.SHOVEL_FEEDBACK}) {
            int i = row(n);
            assertEquals("SHOVEL", Ports.module(i));
            assertEquals("QB-SHOVEL", Ports.disconnect(i));
            assertEquals("CHANGING", Ports.status(i));
        }
    }

    @Test
    public void sharedAnalogConnectorsCarryBothNames() throws IOException {
        File f = new File(projectRoot().getParentFile(), "docs/HARDWARE.md");
        String text = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
        for (int i = 0; i < Ports.COUNT; i++) {
            if (Ports.kind(i) != Ports.Kind.ANALOG) {
                continue;
            }
            for (int j = i + 1; j < Ports.COUNT; j++) {
                if (Ports.kind(j) == Ports.Kind.ANALOG && Ports.hub(j) == Ports.hub(i)
                        && Ports.port(j) / 2 == Ports.port(i) / 2) {
                    String label = Ports.name(i) + " + " + Ports.name(j);
                    String swapped = Ports.name(j) + " + " + Ports.name(i);
                    assertTrue(label, text.contains("`" + label + "`") || text.contains("`" + swapped + "`"));
                }
            }
        }
    }
}
