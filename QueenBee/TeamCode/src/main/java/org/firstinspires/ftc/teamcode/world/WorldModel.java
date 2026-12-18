package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;

/**
 * The world model (AUTONOMY.md 4; lane B). SKELETON: it keeps the start-of-match world and the partner preset; lane B
 * adds the ball tracker, the robot tracks and grid, the HIVE fill belief, the FLOWER beliefs, and the priors, all
 * preallocated, zero allocation per {@link #update}.
 */
public final class WorldModel implements WorldStep {
    private final WorldTable out = new WorldTable();

    /** A fresh world with the INIT partner preset. Setup only. */
    public WorldModel(PartnerPreset partner) {
        out.partnerPreset = partner != null ? partner : PartnerPreset.P0_UNKNOWN;
    }

    @Override
    public void update(Inputs in, RobotState state, LoopContext ctx) {
        // lane B: perception -> tracks -> beliefs (AUTONOMY.md 4 and 5)
    }

    @Override
    public WorldView view() {
        return out;
    }
}
