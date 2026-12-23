package org.firstinspires.ftc.teamcode.logging;

import java.util.LinkedHashMap;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The log header: one flat JSON object in the WPILOG extra header, so any tool can read it without knowing the entries.
 * Built once per OpMode in INIT (it allocates).
 */
public final class LogMetadata {
    /** Bump when the frame layout of {@link InputLog} or an entry of {@link LogSchema} changes. */
    public static final int FORMAT_VERSION = 2;

    /** The {@code commit=} of {@code QueenBee/kinetic.pin}. */
    public static final String KINETIC_PIN = "1e888822c840ae92a60a92d48565fd354a8a8c80";

    /** Which world wrote the log. */
    public enum World { ROBOT, SIM, REPLAY }

    public final String buildHash;
    public final String kineticPin;
    public final String configHash;
    public final String surfaceHashes;
    public final String routeHashes;
    public final String alliance;
    public final World world;
    public final String mode;
    /** The OpMode kind of a hub log, as in its file name; empty in sim and replay logs. */
    public final String kind;
    public final String timing;
    public final long seed;

    private LogMetadata(Builder b) {
        this.buildHash = b.buildHash;
        this.kineticPin = b.kineticPin;
        this.configHash = b.configHash;
        this.surfaceHashes = b.surfaceHashes;
        this.routeHashes = b.routeHashes;
        this.alliance = b.alliance;
        this.world = b.world;
        this.mode = b.mode;
        this.kind = b.kind;
        this.timing = b.timing;
        this.seed = b.seed;
    }

    public static Builder builder() {
        return new Builder();
    }

    public static final class Builder {
        private String buildHash = "unknown";
        private String kineticPin = KINETIC_PIN;
        private String configHash = QbConfig.Meta.CONFIG_HASH;
        private String surfaceHashes = "";
        private String routeHashes = "";
        private String alliance = "";
        private World world = World.ROBOT;
        private String mode = "";
        private String kind = "";
        private String timing = "";
        private long seed;

        public Builder buildHash(String v) {
            buildHash = nn(v);
            return this;
        }

        public Builder alliance(String v) {
            alliance = nn(v);
            return this;
        }

        public Builder world(World v) {
            world = v == null ? World.ROBOT : v;
            return this;
        }

        public Builder mode(String v) {
            mode = nn(v);
            return this;
        }

        public Builder kind(String v) {
            kind = nn(v);
            return this;
        }

        /** The sim timing mode; empty on the robot. */
        public Builder timing(String v) {
            timing = nn(v);
            return this;
        }

        public Builder seed(long v) {
            seed = v;
            return this;
        }

        public LogMetadata build() {
            return new LogMetadata(this);
        }

        private static String nn(String v) {
            return v == null ? "" : v;
        }
    }

    /** Every key is always written, empty or not. */
    public String toJson() {
        StringBuilder sb = new StringBuilder(256);
        sb.append('{');
        str(sb, "source", "queenbee").append(',');
        sb.append("\"format\":").append(FORMAT_VERSION).append(',');
        str(sb, "build", buildHash).append(',');
        str(sb, "kineticPin", kineticPin).append(',');
        str(sb, "configHash", configHash).append(',');
        str(sb, "surfaceHashes", surfaceHashes).append(',');
        str(sb, "routeHashes", routeHashes).append(',');
        str(sb, "alliance", alliance).append(',');
        str(sb, "world", world.name()).append(',');
        str(sb, "mode", mode).append(',');
        str(sb, "kind", kind).append(',');
        str(sb, "timing", timing).append(',');
        str(sb, "seed", Long.toString(seed));
        return sb.append('}').toString();
    }

    /** Reads a header; unknown keys are ignored, and missing ones keep the builder defaults. */
    public static LogMetadata parse(String json) {
        Map<String, String> m = parseFlat(json);
        Builder b = builder();
        b.buildHash = m.getOrDefault("build", b.buildHash);
        b.kineticPin = m.getOrDefault("kineticPin", b.kineticPin);
        b.configHash = m.getOrDefault("configHash", b.configHash);
        b.surfaceHashes = m.getOrDefault("surfaceHashes", "");
        b.routeHashes = m.getOrDefault("routeHashes", "");
        b.alliance(m.get("alliance")).mode(m.get("mode")).kind(m.get("kind")).timing(m.get("timing"));
        for (World w : World.values()) {
            if (w.name().equals(m.get("world"))) {
                b.world(w);
            }
        }
        try {
            b.seed(Long.parseLong(m.getOrDefault("seed", "0")));
        } catch (NumberFormatException e) {
            // keep the default seed
        }
        return b.build();
    }

    /** String and number members as text values, in file order. */
    public static Map<String, String> parseFlat(String json) {
        Map<String, String> out = new LinkedHashMap<>();
        if (json == null) {
            return out;
        }
        int i = json.indexOf('{');
        if (i < 0) {
            return out;
        }
        i++;
        int n = json.length();
        while (i < n) {
            i = skipSpace(json, i);
            if (i >= n || json.charAt(i) == '}') {
                break;
            }
            if (json.charAt(i) == ',') {
                i++;
                continue;
            }
            StringBuilder key = new StringBuilder();
            i = readString(json, i, key);
            i = skipSpace(json, i);
            if (i < n && json.charAt(i) == ':') {
                i++;
            }
            i = skipSpace(json, i);
            StringBuilder value = new StringBuilder();
            if (i < n && json.charAt(i) == '"') {
                i = readString(json, i, value);
            } else {
                while (i < n && json.charAt(i) != ',' && json.charAt(i) != '}') {
                    value.append(json.charAt(i++));
                }
            }
            out.put(key.toString(), value.toString().trim());
        }
        return out;
    }

    private static int skipSpace(String s, int i) {
        while (i < s.length() && Character.isWhitespace(s.charAt(i))) {
            i++;
        }
        return i;
    }

    private static int readString(String s, int i, StringBuilder out) {
        if (i >= s.length() || s.charAt(i) != '"') {
            return i;
        }
        i++;
        while (i < s.length()) {
            char c = s.charAt(i++);
            if (c == '"') {
                break;
            }
            if (c == '\\' && i < s.length()) {
                char e = s.charAt(i++);
                switch (e) {
                    case 'n':
                        out.append('\n');
                        break;
                    case 't':
                        out.append('\t');
                        break;
                    case 'r':
                        out.append('\r');
                        break;
                    case 'u':
                        if (i + 4 <= s.length()) {
                            out.append((char) Integer.parseInt(s.substring(i, i + 4), 16));
                            i += 4;
                        }
                        break;
                    default:
                        out.append(e);
                }
            } else {
                out.append(c);
            }
        }
        return i;
    }

    private static StringBuilder str(StringBuilder sb, String key, String value) {
        sb.append('"').append(key).append("\":\"");
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            if (c == '"' || c == '\\') {
                sb.append('\\').append(c);
            } else if (c < 0x20) {
                sb.append(String.format("\\u%04x", (int) c));
            } else {
                sb.append(c);
            }
        }
        return sb.append('"');
    }
}
