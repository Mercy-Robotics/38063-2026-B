package org.firstinspires.ftc.teamcode.io;

/**
 * The FLOWER shovel v2 (ARCHITECTURE.md 6.2, 10.2; M1-PLAN.md 3.3, G10): a full-robot-width shovel on front-corner pivots.
 * <p>
 * <b>FLOWER only, never a floor scoop</b> (the user's decision, 2026-12-13). No floor pose exists in this interface, its
 * Inputs and Outputs, the sim plant, or {@code ShovelMachine}: they name only STOW and FLOWER-side poses
 * ({@code ShovelOwnerTest} fails on a floor, scoop, ground, or pick identifier in any shovel class, main or sim).
 * <p>
 * <b>One writer.</b> Only the shovel owner sets {@link ShovelOutputs}: nobody in M1 ({@code Robot}'s safe default is
 * {@code commanded = false}, so nothing is sent and nothing moves); from M5 only {@code subsystems/Shovel}.
 * <p>
 * <b>Shape.</b> SHOVEL-SPEC-v2 (proposal, 2026-12-14) drives both corner pivots from one shaft with one servo: one
 * channel, EH servo 0, feedback EH analog 0 (the v1 ports). Its setpoints, the feedback-to-pose map, the pose range, the
 * {@code FAULT_RANGE} stop band, and the drain behavior stay [WAIT SHOVEL-SPEC-v2 CAD approval] (unverified until the
 * CAD is approved) and live in {@code QbConfig} and {@code QbTuning} then. One position command per loop; the cache
 * sends it on change.
 */
public interface ShovelIO {
    /**
     * Channels of the v2 shovel: 1, as SHOVEL-SPEC-v2 has it (one servo on one shaft through both pivots), unverified
     * until the CAD approval. It moves to the generated {@code QbConfig.Shovel} ({@code shovel.channels}) then, and
     * counts as a PLACEHOLDER finding until then.
     */
    int CHANNELS = 1;

    /** Fills {@code in} from hardware, a sim plant, or a log record; channels past {@code in.channels} read NaN. */
    void updateInputs(ShovelInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Nothing is sent while {@code commanded} is false. */
    void applyOutputs(ShovelOutputs out);

    /**
     * The servo channels this loop's command goes to, before the write cache: 0 when not commanded, otherwise the
     * shovel's channel count clamped to 1 to {@link ShovelInputs#MAX_CHANNELS}. Every world uses it, so a second
     * channel is never driven on a one-channel shovel.
     */
    static int channelsToSend(ShovelOutputs out, int channels) {
        if (!out.commanded || Double.isNaN(out.positionCmd) || Double.isInfinite(out.positionCmd)) {
            return 0;
        }
        return Math.max(1, Math.min(ShovelInputs.MAX_CHANNELS, channels));
    }
}
