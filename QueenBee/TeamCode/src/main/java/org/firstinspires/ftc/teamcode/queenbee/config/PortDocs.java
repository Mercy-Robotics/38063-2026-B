package org.firstinspires.ftc.teamcode.queenbee.config;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Builds docs/ports.md (ports, connector labels, module disconnects, printable labels, spares) and robot-config/QueenBee.xml
 * (the Driver Station configuration) from {@link HardwareNames#PORTS}, so the code's names are the single source (rule 21).
 * PortDocsTest compares both files with this output; run the unit tests with {@code -PupdatePortDocs=true} to rewrite them.
 * Pure Java.
 */
public final class PortDocs {
    /** Ports each REV hub has (motor, encoder, servo, digital, analog, I2C). */
    static final int MOTORS = 4;
    static final int ENCODERS = 4;
    static final int SERVOS = 6;
    static final int DIGITALS = 8;
    static final int ANALOGS = 4;
    static final int I2C_BUSES = 4;

    private static final String NL = "\n";

    private PortDocs() {
    }

    /** The hub-side label of a lead's connector: its own label, or every label on a shared connector joined with " + ". */
    public static String hubLabel(Port p) {
        if (!p.hasLead()) {
            return "";
        }
        List<String> names = new ArrayList<>();
        for (Port q : HardwareNames.PORTS) {
            if (q.hasLead() && q.hub == p.hub && q.connector().equals(p.connector()) && !names.contains(q.label())) {
                names.add(q.label());
            }
        }
        return join(names, " + ");
    }

    /** Module disconnects in table order: disconnect name to the labels of the leads through it. */
    public static Map<String, List<String>> disconnects() {
        Map<String, List<String>> m = new LinkedHashMap<>();
        for (Port p : HardwareNames.PORTS) {
            if (p.disconnect.isEmpty()) {
                continue;
            }
            List<String> l = m.get(p.disconnect);
            if (l == null) {
                l = new ArrayList<>();
                m.put(p.disconnect, l);
            }
            l.add(p.label());
        }
        return m;
    }

    /** Ports with nothing on them, computed from PORTS. */
    public static List<String> spares() {
        List<String> out = new ArrayList<>();
        for (Port.Hub hub : Port.Hub.values()) {
            freeNumbered(out, hub, Port.Kind.MOTOR, MOTORS);
            freeNumbered(out, hub, Port.Kind.ENCODER, ENCODERS);
            freeNumbered(out, hub, Port.Kind.SERVO, SERVOS);
            freePaired(out, hub, Port.Kind.DIGITAL, DIGITALS);
            freePaired(out, hub, Port.Kind.ANALOG, ANALOGS);
            freeNumbered(out, hub, Port.Kind.I2C, I2C_BUSES);
        }
        return out;
    }

    private static boolean usesChannel(Port p, Port.Hub hub, Port.Kind kind, int ch) {
        if (p.hub != hub || p.channel != ch || p.powerOnly) {
            return false;
        }
        return p.kind == kind || (kind == Port.Kind.I2C && p.kind == Port.Kind.BUILT_IN);
    }

    private static void freeNumbered(List<String> out, Port.Hub hub, Port.Kind kind, int count) {
        List<String> free = new ArrayList<>();
        for (int ch = 0; ch < count; ch++) {
            boolean used = false;
            for (Port p : HardwareNames.PORTS) {
                used |= usesChannel(p, hub, kind, ch);
            }
            if (!used) {
                free.add(String.valueOf(ch));
            }
        }
        if (!free.isEmpty()) {
            out.add(hub.code + " " + kind.word + " " + join(free, ", "));
        }
    }

    private static void freePaired(List<String> out, Port.Hub hub, Port.Kind kind, int count) {
        for (int first = 0; first < count; first += 2) {
            String connector = hub.code + " " + kind.word + " " + first + "-" + (first + 1);
            List<String> onIt = new ArrayList<>();
            List<Integer> freeCh = new ArrayList<>();
            for (int ch = first; ch <= first + 1; ch++) {
                boolean used = false;
                for (Port p : HardwareNames.PORTS) {
                    used |= usesChannel(p, hub, kind, ch);
                }
                if (!used) {
                    freeCh.add(ch);
                }
            }
            for (Port p : HardwareNames.PORTS) {
                if (p.hub == hub && p.kind == kind && p.connector().equals(connector) && !onIt.contains(p.label())) {
                    onIt.add(p.label());
                }
            }
            if (onIt.isEmpty()) {
                out.add(connector + " (whole connector)");
            } else {
                for (int ch : freeCh) {
                    out.add(hub.code + " " + kind.word + " " + ch + " (free channel on the " + join(onIt, " + ")
                            + " connector)");
                }
            }
        }
    }

    /** docs/ports.md. */
    public static String markdown() {
        StringBuilder b = new StringBuilder();
        b.append("# Queen Bee ports and connector labels").append(NL).append(NL);
        b.append("Generated from `HardwareNames.PORTS` by `PortDocs` (both in `TeamCode/src/main/java/org/firstinspires/ftc/")
                .append("teamcode/queenbee/config/`). Do not edit this file by hand. Change `HardwareNames`, then run ")
                .append("`.\\gradlew.bat --offline :TeamCode:testDebugUnitTest -PupdatePortDocs=true` to rewrite this file and ")
                .append("`robot-config/QueenBee.xml`. `PortDocsTest` fails while either file differs from the code.")
                .append(NL).append(NL);
        b.append("Label rule (standing rule 21): every lead carries its configuration name at both ends. A device's second lead ")
                .append("adds its role in parentheses: `(enc)` for a motor's encoder cable, `(enc: turret)` for the turret ")
                .append("Through Bore that the SDK reads through the `frontLeft` motor's encoder port, and `(emitter power)` for ")
                .append("the S2 emitter's power-only lead. A hub connector shared by two devices through a Y lead carries both ")
                .append("names joined with \" + \". A module disconnect (rule 15) shared by several leads carries the module's ")
                .append("`QB-<MECHANISM>` name; a one-lead disconnect (each drive motor's latched JST VH power connector) carries ")
                .append("the lead's configuration name. There are no limit or zero switches (rule 20).").append(NL).append(NL);
        b.append("CH is the Control Hub; EH is the Expansion Hub.").append(NL).append(NL);

        b.append("## Ports").append(NL).append(NL);
        b.append("| Config name | Connector label | Hub port | Hub-side label | Part | Job | Module | Module disconnect | Note |")
                .append(NL);
        b.append("|---|---|---|---|---|---|---|---|---|").append(NL);
        for (Port p : HardwareNames.PORTS) {
            b.append("| ").append(p.name)
                    .append(" | ").append(p.hasLead() ? "`" + p.label() + "`" : "none (built in)")
                    .append(" | ").append(p.port())
                    .append(" | ").append(p.hasLead() ? "`" + hubLabel(p) + "`" : "none")
                    .append(" | ").append(p.part)
                    .append(" | ").append(p.job)
                    .append(" | ").append(p.module)
                    .append(" | ").append(p.disconnect.isEmpty() ? "none (plugs into the hub)" : "`" + p.disconnect + "`")
                    .append(" | ").append(p.note.isEmpty() ? " " : p.note)
                    .append(" |").append(NL);
        }
        b.append(NL);

        b.append("## Module disconnects").append(NL).append(NL);
        b.append("Each module's leads leave through a labeled, locking disconnect at the module boundary (rule 15): one shared ")
                .append("`QB-<MECHANISM>` disconnect, or, in the two drive modules, one latched JST VH per motor power lead ")
                .append("labeled with the motor's configuration name. Only the chassis modules (")
                .append(join(HardwareNames.CHASSIS_MODULES, " and ")).append(": ").append(join(code(chassisNames()), ", "))
                .append(") have no disconnect, because the hubs are on the chassis too. `PortDocsTest` fails if any other ")
                .append("lead has no labeled disconnect (`ModuleWiring`).")
                .append(NL).append(NL);
        b.append("| Disconnect | Module | Leads through it |").append(NL);
        b.append("|---|---|---|").append(NL);
        for (Map.Entry<String, List<String>> e : disconnects().entrySet()) {
            b.append("| `").append(e.getKey()).append("` | ").append(ModuleWiring.moduleOf(HardwareNames.PORTS, e.getKey()))
                    .append(" | ").append(join(code(e.getValue()), ", ")).append(" |").append(NL);
        }
        b.append(NL);

        b.append("## Printable labels").append(NL).append(NL);
        b.append("Print each line once for the device end and once for the hub end of the lead.").append(NL).append(NL);
        b.append("```").append(NL);
        List<String> seen = new ArrayList<>();
        for (Port p : HardwareNames.PORTS) {
            if (p.hasLead() && !seen.contains(p.label())) {
                seen.add(p.label());
                b.append(p.label()).append(NL);
            }
        }
        b.append("```").append(NL).append(NL);
        b.append("Shared hub connectors (label the Y lead's hub end):").append(NL).append(NL);
        b.append("```").append(NL);
        List<String> shared = new ArrayList<>();
        for (Port p : HardwareNames.PORTS) {
            String h = hubLabel(p);
            if (p.hasLead() && !h.equals(p.label()) && !shared.contains(h)) {
                shared.add(h);
                b.append(h).append(NL);
            }
        }
        b.append("```").append(NL).append(NL);
        b.append("Module disconnects (label both halves):").append(NL).append(NL);
        b.append("```").append(NL);
        for (String d : disconnects().keySet()) {
            b.append(d).append(NL);
        }
        b.append("```").append(NL).append(NL);

        b.append("## Spare ports").append(NL).append(NL);
        for (String s : spares()) {
            b.append("- ").append(s).append(NL);
        }
        return b.toString();
    }

    /** robot-config/QueenBee.xml: the Driver Station configuration for both hubs (USB cameras are added with Scan). */
    public static String robotConfigXml() {
        StringBuilder b = new StringBuilder();
        b.append("<?xml version='1.0' encoding='UTF-8' standalone='yes' ?>").append(NL);
        b.append("<!-- Generated from HardwareNames.PORTS by PortDocs. Do not edit by hand: change HardwareNames and rerun the unit")
                .append(NL);
        b.append("     tests with -PupdatePortDocs=true. Copy to the Control Hub's /sdcard/FIRST/ and activate it on the Driver")
                .append(NL);
        b.append("     Station. The USB cameras (");
        List<String> usb = new ArrayList<>();
        for (Port p : HardwareNames.PORTS) {
            if (p.kind == Port.Kind.USB) {
                usb.add(p.name + " on " + p.port());
            }
        }
        b.append(join(usb, ", ")).append(") carry per-unit serial numbers:").append(NL);
        b.append("     add them with Scan on the Driver Station. Expansion Hub address 2 [VERIFY]. -->").append(NL);
        b.append("<Robot type=\"FirstInspires-FTC\">").append(NL);
        b.append("    <LynxUsbDevice name=\"Control Hub Portal\" serialNumber=\"(embedded)\" parentModuleAddress=\"173\">")
                .append(NL);
        module(b, Port.Hub.EH, "Expansion Hub 2", 2);
        module(b, Port.Hub.CH, "Control Hub", 173);
        b.append("    </LynxUsbDevice>").append(NL);
        b.append("</Robot>").append(NL);
        return b.toString();
    }

    private static void module(StringBuilder b, Port.Hub hub, String name, int address) {
        b.append("        <LynxModule name=\"").append(name).append("\" port=\"").append(address).append("\">").append(NL);
        Port.Kind[] order = {Port.Kind.MOTOR, Port.Kind.SERVO, Port.Kind.DIGITAL, Port.Kind.ANALOG, Port.Kind.BUILT_IN,
                Port.Kind.I2C};
        for (Port.Kind k : order) {
            List<Port> rows = new ArrayList<>();
            for (Port p : HardwareNames.PORTS) {
                if (p.hub == hub && p.kind == k && p.xmlTag != null) {
                    int i = 0;
                    while (i < rows.size() && rows.get(i).channel <= p.channel) {
                        i++;
                    }
                    rows.add(i, p);
                }
            }
            for (Port p : rows) {
                b.append("            <").append(p.xmlTag).append(" name=\"").append(p.name).append("\"");
                if (k == Port.Kind.I2C || k == Port.Kind.BUILT_IN) {
                    b.append(" port=\"0\" bus=\"").append(p.channel).append("\"");
                } else {
                    b.append(" port=\"").append(p.channel).append("\"");
                }
                b.append(" />").append(NL);
            }
        }
        b.append("        </LynxModule>").append(NL);
    }

    /** Configuration names of the chassis leads (no module disconnect), in table order. */
    static List<String> chassisNames() {
        List<String> out = new ArrayList<>();
        for (Port p : HardwareNames.PORTS) {
            if (ModuleWiring.isChassis(p.module) && !out.contains(p.name)) {
                out.add(p.name);
            }
        }
        return out;
    }

    private static List<String> code(List<String> in) {
        List<String> out = new ArrayList<>();
        for (String s : in) {
            out.add("`" + s + "`");
        }
        return out;
    }

    private static String join(List<String> parts, String sep) {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < parts.size(); i++) {
            if (i > 0) {
                b.append(sep);
            }
            b.append(parts.get(i));
        }
        return b.toString();
    }
}
