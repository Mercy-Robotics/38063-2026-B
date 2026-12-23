package org.firstinspires.ftc.teamcode.logging;

/**
 * Entry metadata text in the exact form Kinetic's export writes it (key order included), so equal entries give equal
 * bytes. Built in INIT only.
 */
public final class LogMetadataJson {
    private LogMetadataJson() {
    }

    public static final String MARKS = "{\"source\":\"kinetic\",\"format\":\"mark\"}";

    /** {@code double[] [x, y, headingRad]} in meters, frame {@code pedro} or {@code ftc}; {@code role} may be null. */
    public static String pose(String role, String frame) {
        return build("pose", role, null, "m", frame);
    }

    /** A plain value entry; each part may be null. */
    public static String value(String role, String group, String units) {
        return build(null, role, group, units, null);
    }

    /** A {@link LogRecord} entry: Kinetic skips it on import, replay reads it. */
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
        member(sb, "frame", frame);
        return sb.append('}').toString();
    }

    private static void member(StringBuilder sb, String key, String value) {
        if (value != null && !value.isEmpty()) {
            sb.append(",\"").append(key).append("\":\"").append(value).append('"');
        }
    }
}
