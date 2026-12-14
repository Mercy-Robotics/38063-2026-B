package org.firstinspires.ftc.teamcode.logging;

/**
 * Entry metadata text in the exact form Kinetic's export writes it ({@code wpilogMap.ts topicMetadata}, KINETIC-PLAN.md
 * 22): a JSON object starting with {@code "source":"kinetic"}, then {@code kind}, {@code role}, {@code group},
 * {@code units}, and {@code frame}, only the keys that are set, in that order. Equal text keeps Queen Bee's bytes equal to
 * the app's, which {@code WpilogRoundTripTest} checks against a fixture the app wrote. Built in INIT only.
 */
public final class LogMetadataJson {
    private LogMetadataJson() {
    }

    /** The {@code Kinetic/Marks} entry's metadata. */
    public static final String MARKS = "{\"source\":\"kinetic\",\"format\":\"mark\"}";

    /** A pose entry: {@code double[] [x, y, headingRad]} in meters, frame {@code pedro} or {@code ftc}, role optional. */
    public static String pose(String role, String frame) {
        return build("pose", role, null, "m", frame);
    }

    /** A plain value entry (number, boolean, text, or array): role, group, and units optional. */
    public static String value(String role, String group, String units) {
        return build(null, role, group, units, null);
    }

    /**
     * A Queen Bee raw record entry ({@code Inputs/<group>}, {@code Outputs/<group>}): Kinetic skips the {@code raw} type
     * on import; replay reads it. {@code format} names the layout, {@code version} its {@link LogMetadata#FORMAT_VERSION}.
     */
    public static String raw(String group) {
        return "{\"source\":\"queenbee\",\"format\":\"logrecord\",\"version\":" + LogMetadata.FORMAT_VERSION
                + ",\"group\":\"" + group + "\"}";
    }

    private static String build(String kind, String role, String group, String units, String frame) {
        StringBuilder sb = new StringBuilder("{\"source\":\"kinetic\"");
        member(sb, "kind", kind);
        member(sb, "role", role);
        member(sb, "group", group);
        member(sb, "units", units);
        if ("pose".equals(kind)) {
            member(sb, "frame", frame);
        }
        return sb.append('}').toString();
    }

    private static void member(StringBuilder sb, String key, String value) {
        if (value != null && !value.isEmpty()) {
            sb.append(",\"").append(key).append("\":\"").append(value).append('"');
        }
    }
}
