package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.logging.WpiStruct;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;
import org.junit.Test;

import java.util.List;
import java.util.Map;

/**
 * {@code WpiStructTest} (SIM-3D-DESIGN 3.4): the struct schemas are WPILib's exact texts, every nested type has its own
 * schema entry, the sizes the schemas give match the encoders (Pose2d 24, Translation3d 24, Pose3d 56 bytes), and an
 * encoded Pose3d array reads back field by field through the independent reader's schema decoder.
 */
public class WpiStructTest {
    /** WPILib's {@code wpimath} struct schemas (geometry/struct), as AdvantageScope expects them. */
    private static final String[][] WPILIB = {
            {"Translation2d", "double x;double y"},
            {"Rotation2d", "double value"},
            {"Pose2d", "Translation2d translation;Rotation2d rotation"},
            {"Translation3d", "double x;double y;double z"},
            {"Quaternion", "double w;double x;double y;double z"},
            {"Rotation3d", "Quaternion q"},
            {"Pose3d", "Translation3d translation;Rotation3d rotation"}};

    @Test
    public void schemasAreWpilibsAndNestedTypesComeFirst() {
        assertEquals(WPILIB.length, WpiStruct.NAMES.length);
        for (int i = 0; i < WPILIB.length; i++) {
            assertEquals(WPILIB[i][0], WpiStruct.NAMES[i]);
            assertEquals(WPILIB[i][0], WPILIB[i][1], WpiStruct.SCHEMAS[i]);
            // every struct type a schema names is declared earlier in the list
            for (String field : WpiStruct.SCHEMAS[i].split(";")) {
                String type = field.trim().split("\\s+")[0];
                if (!"double".equals(type)) {
                    boolean earlier = false;
                    for (int j = 0; j < i; j++) {
                        earlier |= WpiStruct.NAMES[j].equals(type);
                    }
                    assertEquals(WPILIB[i][0] + " uses " + type, true, earlier);
                }
            }
        }
    }

    @Test
    public void schemaEntriesAndSizesReadBack() {
        WpilogWriter w = WpilogWriter.growable();
        w.header("");
        int next = WpiStruct.writeSchemas(w, 1);
        assertEquals(1 + WpiStruct.NAMES.length, next);
        IndependentWpilog log = new IndependentWpilog(w.toBytes());
        for (String[] s : WPILIB) {
            IndependentWpilog.Entry e = log.entry("/.schema/struct:" + s[0]);
            assertEquals("structschema", e.type);
            assertEquals(1, e.payloads.size());
            assertEquals(0L, (long) e.times.get(0));
            assertEquals(s[1], log.schemas.get(s[0]));
        }
        assertEquals(WpiStruct.POSE2D_BYTES, log.structSize("Pose2d"));
        assertEquals(WpiStruct.TRANSLATION3D_BYTES, log.structSize("Translation3d"));
        assertEquals(WpiStruct.POSE3D_BYTES, log.structSize("Pose3d"));
        assertEquals(32, log.structSize("Rotation3d"));
    }

    @Test
    public void encodedPosesDecodeFieldByField() {
        WpilogWriter w = WpilogWriter.growable();
        w.header("");
        int id = WpiStruct.writeSchemas(w, 1);
        w.start(id, "P", WpiStruct.POSE3D_ARRAY, "", 0);
        w.start(id + 1, "Q", WpiStruct.POSE2D, "", 0);
        byte[] b = new byte[2 * WpiStruct.POSE3D_BYTES];
        int o = WpiStruct.putPose3d(b, 0, 1.0, -2.0, 0.5, 0.5, 0.5, -0.5, 0.5);
        assertEquals(WpiStruct.POSE3D_BYTES, o);
        o = WpiStruct.putPose3d(b, o, -0.25, 3.5, 1.25, 1.0, 0.0, 0.0, 0.0);
        w.appendRaw(id, 20_000L, b, 0, o);
        byte[] p = new byte[WpiStruct.POSE2D_BYTES];
        assertEquals(WpiStruct.POSE2D_BYTES, WpiStruct.putPose2d(p, 0, 0.75, -1.5, 2.0));
        w.appendRaw(id + 1, 40_000L, p, 0, p.length);
        IndependentWpilog log = new IndependentWpilog(w.toBytes());
        IndependentWpilog.Entry e = log.entry("P");
        List<Map<String, Double>> poses = log.decodeAll(e.type, e.payloads.get(0));
        assertEquals(2, poses.size());
        Map<String, Double> a = poses.get(0);
        assertArrayEquals(new double[]{1.0, -2.0, 0.5, 0.5, 0.5, -0.5, 0.5}, new double[]{
                a.get("translation.x"), a.get("translation.y"), a.get("translation.z"), a.get("rotation.q.w"),
                a.get("rotation.q.x"), a.get("rotation.q.y"), a.get("rotation.q.z")}, 0.0);
        assertEquals(3.5, poses.get(1).get("translation.y"), 0.0);
        Map<String, Double> q = log.decodeAll(log.entry("Q").type, log.entry("Q").payloads.get(0)).get(0);
        assertEquals(0.75, q.get("translation.x"), 0.0);
        assertEquals(-1.5, q.get("translation.y"), 0.0);
        assertEquals(2.0, q.get("rotation.value"), 0.0);
        assertEquals(40_000L, (long) log.entry("Q").times.get(0));
    }

    @Test
    public void doublesRoundTrip() {
        byte[] b = new byte[8];
        for (double v : new double[]{0.0, -0.0, 1.0, -12.5, Math.PI, Double.MIN_VALUE, 1e300}) {
            WpiStruct.putDouble(b, 0, v);
            assertEquals(Double.doubleToRawLongBits(v), Double.doubleToRawLongBits(WpiStruct.getDouble(b, 0)));
        }
    }
}
