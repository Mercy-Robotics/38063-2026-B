package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;

/**
 * Steps 9 and 11 on plain inputs: every device connected, the EH link up, the battery at 12 V. Tests change the inputs
 * between loops.
 */
final class SuperRig {
    static final double DT = 0.02;

    final Superstructure sup = new Superstructure(new CountingKineticPort());
    final Inputs in = new Inputs();
    final Outputs out = new Outputs();
    final RobotState state = new RobotState();
    final Requests req = state.requests;
    final LoopContext ctx = new LoopContext();

    SuperRig() {
        GateCrank.forgetLeftOpen();
        state.tuning = new TuningShadow();
        connectAll(true);
        in.hub.ehLink = HubInputs.Link.LINK_OK;
        in.hub.ehBulkOk = true;
        in.hub.chBulkOk = true;
        in.hub.batteryV = 12.0;
        in.hub.batteryFresh = true;
        in.match.phase = MatchInputs.Phase.INIT;
        in.match.opModeKind = MatchInputs.Kind.TELEOP;
        sup.reset(state, 0.0);
    }

    void connectAll(boolean on) {
        in.drive.connected = on;
        in.odometry.connected = on;
        in.imu.connected = on;
        in.turret.connected = on;
        in.shooter.connected = on;
        in.lift.connected = on;
        in.indexer.connected = on;
        in.intake.connected = on;
        in.shovel.connected = on;
        for (int i = 0; i < in.walls.connected.length; i++) {
            in.walls.connected[i] = on;
        }
        in.limelight.connected = on;
        in.webcam.connected = on;
        in.led.connected = on;
        in.gamepad.connected[0] = on;
        in.gamepad.connected[1] = on;
    }

    /** INIT with the turret confirmed on its stop and the lift on its floor, then START. */
    void startTeleOp() {
        req.initConfirm = true;
        req.countEntry = 0;
        loop();
        req.initConfirm = false;
        req.countEntry = Requests.NO_COUNT_ENTRY;
        in.match.phase = MatchInputs.Phase.RUNNING;
        in.match.started = true;
    }

    /** One loop of {@link #DT}. */
    void loop() {
        loop(DT);
    }

    void loop(double dtS) {
        ctx.loopIndex++;
        ctx.dtS = dtS;
        ctx.dtCappedS = Math.min(dtS, 0.05);
        ctx.tS += dtS;
        ctx.nowNs = (long) (ctx.tS * 1e9);
        out.safeDefaults();
        sup.update(in, state, req, ctx, out);
        sup.mechanisms(in, state, ctx, out);
        answerRezero();
    }

    /** How far the last re-zero's upward push left the lift above its floor (counts). */
    private long raised;

    /** A healthy lift on its floor answers a re-zero: up when pushed up, then down to the floor again. */
    private void answerRezero() {
        if (sup.lift.state() != SuperState.Lift.REZERO) {
            raised = 0;
            return;
        }
        long step = out.lift.power > 0.0 ? 40 : out.lift.power < 0.0 && raised > 0 ? -40 : 0;
        raised += step;
        in.lift.rawCounts += step;
        in.lift.rawCountsPerS = step / DT;
    }

    SuperState s() {
        return state.sup;
    }
}
