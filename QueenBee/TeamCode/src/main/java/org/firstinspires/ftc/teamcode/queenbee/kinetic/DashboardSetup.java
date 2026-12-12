package org.firstinspires.ftc.teamcode.queenbee.kinetic;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;

/**
 * Kinetic setup once at app start (research/05-kinetic-contract.md "One setup method"): field frame, tunables for every config
 * class, robot size, and controller labels, all through {@link KineticBridge} (no compile-time Kinetic dependency). Without the
 * Kinetic library this does nothing. Never throws into the app.
 */
public final class DashboardSetup {
    private DashboardSetup() {
    }

    @OnCreateEventLoop
    public static void register(Context context, FtcEventLoop eventLoop) {
        try {
            KineticBridge.create().setup();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }
}
