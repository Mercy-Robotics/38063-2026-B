package org.firstinspires.ftc.teamcode.queenbee.config;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Standing rules 15 and 21 for the port plan: every lead of a module leaves through a labeled, locking disconnect at the module
 * boundary, and that disconnect carries a name the code uses. Pure Java; {@code PortDocsTest} runs it on
 * {@link HardwareNames#PORTS} and on broken plans.
 * <p>
 * A module (any module not in {@link HardwareNames#CHASSIS_MODULES}) passes when its leads use exactly one of two layouts:
 * <ul>
 * <li>one shared disconnect named {@code QB-<MODULE>} that every lead of the module passes through (for example QB-TURRET), or</li>
 * <li>one disconnect per lead, labeled with that lead's configuration name (the drive modules: each motor's latched JST VH
 * power connector is labeled "frontLeft", "backLeft", and so on, as in the CAD's drive_left module).</li>
 * </ul>
 * Chassis leads ({@link HardwareNames#CHASSIS_MODULES}) plug straight into the hubs and must not name a disconnect.
 */
public final class ModuleWiring {
    private ModuleWiring() {
    }

    /** The shared disconnect name of a module, for example "QB-TURRET". */
    public static String sharedName(String module) {
        return "QB-" + module;
    }

    /** True if the module is fixed to the chassis, so its leads plug straight into a hub. */
    public static boolean isChassis(String module) {
        return HardwareNames.CHASSIS_MODULES.contains(module);
    }

    /** Every rule 15 or 21 problem in the plan, in table order; empty when the plan complies. */
    public static List<String> problems(Port[] ports) {
        List<String> out = new ArrayList<>();
        Map<String, List<Port>> byModule = new LinkedHashMap<>();
        Map<String, String> perLeadOwner = new LinkedHashMap<>();
        for (Port p : ports) {
            String where = "lead '" + p.label() + "' (" + p.port() + ")";
            if (p.module == null || p.module.isEmpty()) {
                out.add(where + " has no module");
                continue;
            }
            if (isChassis(p.module)) {
                if (!p.disconnect.isEmpty()) {
                    out.add(where + " is a chassis lead (" + p.module + ") but names the disconnect '" + p.disconnect
                            + "'");
                }
                continue;
            }
            if (!p.hasLead()) {
                out.add(where + " in module " + p.module + " has no lead to take through a disconnect");
                continue;
            }
            if (p.disconnect.isEmpty()) {
                out.add(where + " in module " + p.module + " has no labeled disconnect (rule 15)");
                continue;
            }
            boolean shared = p.disconnect.equals(sharedName(p.module));
            boolean perLead = p.disconnect.equals(p.name);
            if (!shared && !perLead) {
                out.add(where + " in module " + p.module + " passes the disconnect '" + p.disconnect + "', which is neither '"
                        + sharedName(p.module) + "' nor the lead's configuration name '" + p.name + "' (rule 21)");
                continue;
            }
            if (perLead) {
                String owner = perLeadOwner.get(p.disconnect);
                if (owner != null) {
                    out.add(where + " shares the per-lead disconnect '" + p.disconnect + "' with " + owner);
                    continue;
                }
                perLeadOwner.put(p.disconnect, where);
            }
            List<Port> l = byModule.get(p.module);
            if (l == null) {
                l = new ArrayList<>();
                byModule.put(p.module, l);
            }
            l.add(p);
        }
        for (Map.Entry<String, List<Port>> e : byModule.entrySet()) {
            int shared = 0;
            int perLead = 0;
            for (Port p : e.getValue()) {
                if (p.disconnect.equals(sharedName(e.getKey()))) {
                    shared++;
                } else {
                    perLead++;
                }
            }
            if (shared > 0 && perLead > 0) {
                out.add("module " + e.getKey() + " mixes its shared disconnect '" + sharedName(e.getKey()) + "' ("
                        + shared + " leads) with per-lead disconnects (" + perLead + " leads): use one layout (rule 15)");
            }
        }
        return out;
    }

    /** The module a disconnect belongs to (the first lead through it), for the docs. */
    public static String moduleOf(Port[] ports, String disconnect) {
        for (Port p : ports) {
            if (p.disconnect.equals(disconnect)) {
                return p.module;
            }
        }
        return "";
    }
}
