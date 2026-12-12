package org.firstinspires.ftc.teamcode.queenbee.hardware;

import java.util.ArrayList;
import java.util.List;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Null-safe device lookup. A missing device returns null and adds one plain line to {@link #missing()}, so a missing device
 * disables its subsystem instead of crashing INIT (the Kinetic template rule).
 */
public final class Devices {
    private final HardwareMap map;
    private final List<String> missing = new ArrayList<>();

    public Devices(HardwareMap map) {
        this.map = map;
    }

    public <T> T get(Class<T> type, String name) {
        T d = null;
        try {
            d = map.tryGet(type, name);
        } catch (Throwable ignored) {
            // wrong type in the configuration: treat as missing
        }
        if (d == null) {
            missing.add(name + " (" + type.getSimpleName() + ")");
        }
        return d;
    }

    public List<String> missing() {
        return missing;
    }

    public HardwareMap map() {
        return map;
    }
}
