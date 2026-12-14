package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;

/**
 * One hub's MANUAL bulk cache (ARCHITECTURE.md 5.3, 7.2; {@code HubBulkTest}): MANUAL mode set once at build time, one
 * {@code clearBulkCache} per loop at step 2 (before any read), and one explicit bulk read at the start of step 3, so a
 * failed read is seen (the SDK's placeholder data) instead of read silently through the device getters. Every device
 * read on the hub after that comes from the cache and costs no transaction. Exceptions are caught and counted.
 */
final class HubBulk {
    final Dev.Hub dev;
    final int id;
    private final Faults faults;
    private final TxCounter tx;

    HubBulk(Dev.Hub dev, String name, Faults faults, TxCounter tx) {
        this.dev = dev;
        this.faults = faults;
        this.tx = tx;
        this.id = faults.register(name);
        if (dev == null) {
            faults.setConnected(id, false);
            return;
        }
        try {
            dev.setManualBulkCaching();
        } catch (Throwable t) {
            faults.fault(id);
        }
    }

    boolean present() {
        return dev != null;
    }

    /** Step 2: one clear (a local cache reset, no transaction). */
    void clear() {
        if (dev == null) {
            return;
        }
        try {
            dev.clearBulkCache();
        } catch (Throwable t) {
            faults.fault(id);
        }
    }

    /** One bulk read counted as {@code kind} ({@link TxKind#BULK} or {@link TxKind#EH_PROBE}); false on any failure. */
    boolean read(TxKind kind) {
        if (dev == null) {
            return false;
        }
        tx.add(kind, id);
        boolean ok;
        try {
            ok = dev.bulkRead() && !dev.notResponding();
        } catch (Throwable t) {
            ok = false;
        }
        if (ok) {
            faults.setConnected(id, true);
        } else {
            faults.fault(id);
        }
        return ok;
    }
}
