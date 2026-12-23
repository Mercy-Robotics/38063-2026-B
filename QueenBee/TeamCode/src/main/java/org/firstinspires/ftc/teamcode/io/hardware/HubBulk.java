package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;

/**
 * One hub's MANUAL bulk cache: one clear at the start of the loop, then one explicit bulk read, so a failed read is seen
 * instead of read silently through the device getters. Device reads after it cost no transaction.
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

    /** A local cache reset, no transaction. */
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
