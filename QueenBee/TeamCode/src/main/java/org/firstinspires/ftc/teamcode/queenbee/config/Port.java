package org.firstinspires.ftc.teamcode.queenbee.config;

/**
 * One lead in the port plan ({@link HardwareNames#PORTS}, the single source for the Driver Station configuration, the connector
 * labels, and docs/ports.md). Pure Java, plain data.
 * <p>
 * Label convention (rule 21): a lead's connector label is its configuration name. A device's second lead adds its role in
 * parentheses (for example "frontLeft (enc: turret)" for the turret Through Bore on the front-left motor's encoder port). A hub
 * connector shared by two devices carries both names joined with " + " ({@code PortDocs.hubLabel}).
 */
public final class Port {
    /** Which REV hub. */
    public enum Hub {
        CH("CH", "Control Hub"),
        EH("EH", "Expansion Hub");

        public final String code;
        public final String title;

        Hub(String code, String title) {
            this.code = code;
            this.title = title;
        }
    }

    /** Kind of hub port. DIGITAL and ANALOG connectors carry two channels each (n and n+1, n even). */
    public enum Kind {
        MOTOR("motor"),
        ENCODER("encoder"),
        SERVO("servo"),
        DIGITAL("digital"),
        ANALOG("analog"),
        I2C("I2C"),
        USB("USB"),
        BUILT_IN("I2C");

        public final String word;

        Kind(String word) {
            this.word = word;
        }
    }

    /** Configuration name (equal to a {@link HardwareNames} constant). */
    public final String name;
    /** Driver Station configuration device type (the XML tag), or null when the lead is not its own configuration entry. */
    public final String xmlTag;
    public final Hub hub;
    public final Kind kind;
    /** Port, channel, or I2C bus number. USB: 3 = the USB 3.0 port, 2 = the USB 2.0 port. */
    public final int channel;
    public final String part;
    public final String job;
    /**
     * Module name: the mechanism as in the part numbers QB-MECHANISM-NN (for example "TURRET"), with a side for the two
     * mirrored drive modules ("DRIVE_LEFT", "DRIVE_RIGHT"; part numbers QB-DRIVE-NN).
     */
    public final String module;
    /**
     * The locking disconnect this lead passes through at its module boundary: the module's shared "QB-MODULE" disconnect (for
     * example "QB-TURRET"), the lead's own configuration name for a one-lead disconnect (the drive motors, for example
     * "frontLeft"), or "" only for a chassis lead that plugs straight into a hub ({@link HardwareNames#CHASSIS_MODULES}).
     * {@link ModuleWiring} checks it.
     */
    public final String disconnect;
    /** "" for the device's main lead; otherwise the lead's role, added to the label in parentheses. */
    public final String leadRole;
    /** True for a lead that uses only the connector's power pins (no signal channel). */
    public final boolean powerOnly;
    public final String note;

    Port(String name, String xmlTag, Hub hub, Kind kind, int channel, String part, String job, String module,
         String disconnect, String leadRole, boolean powerOnly, String note) {
        this.name = name;
        this.xmlTag = xmlTag;
        this.hub = hub;
        this.kind = kind;
        this.channel = channel;
        this.part = part;
        this.job = job;
        this.module = module;
        this.disconnect = disconnect;
        this.leadRole = leadRole;
        this.powerOnly = powerOnly;
        this.note = note;
    }

    /** The port in words, for example "CH motor 0", "CH analog 1", "CH I2C 3", or "CH USB 3.0". */
    public String port() {
        if (powerOnly && (kind == Kind.DIGITAL || kind == Kind.ANALOG)) {
            return connector() + " (power pins only)";
        }
        switch (kind) {
            case USB:
                return hub.code + " USB " + channel + ".0";
            case BUILT_IN:
                return hub.code + " I2C " + channel + " (built in)";
            default:
                return hub.code + " " + kind.word + " " + channel;
        }
    }

    /** The physical hub connector, for example "CH analog 0-1" (two channels per digital or analog connector). */
    public String connector() {
        if (kind == Kind.DIGITAL || kind == Kind.ANALOG) {
            int first = channel - (channel % 2);
            return hub.code + " " + kind.word + " " + first + "-" + (first + 1);
        }
        return port();
    }

    /** True if the lead has a connector to label (the built-in IMU has none). */
    public boolean hasLead() {
        return kind != Kind.BUILT_IN;
    }

    /** The device-side connector label: the configuration name, plus the lead's role for a second lead. */
    public String label() {
        if (!hasLead()) {
            return "";
        }
        return leadRole.isEmpty() ? name : name + " (" + leadRole + ")";
    }
}
