package org.firstinspires.ftc.teamcode.sim.auto;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.AutoWiring;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.world.WorldStep;

import java.util.function.UnaryOperator;

/** The AUTO wiring on the whole robot loop in the sim, from the planner's start pose. */
final class AutoRig {
    final RobotHooks hooks;
    final AutoRequestSource src;
    final MatchRunner r;

    AutoRig(int seed, TuningShadow view, WorldStep world) {
        this(seed, new SimKineticPort(), view, world, h -> h);
    }

    /** {@code wrap} changes the hooks that the robot gets; {@link #hooks} keeps the originals. */
    AutoRig(int seed, SimKineticPort kinetic, TuningShadow view, WorldStep world, UnaryOperator<RobotHooks> wrap) {
        hooks = AutoWiring.hooks(null, kinetic, new RobotHooks().withTuning(view), world);
        src = (AutoRequestSource) hooks.requests;
        r = new MatchRunner(new SimWorld.Options().seed(seed).start(PlanField.START_X, PlanField.START_Y,
                PlanField.START_H), SimTiming.Mode.CHARGED, kinetic, wrap.apply(hooks));
        r.kind(MatchInputs.Kind.AUTO);
    }

    /** The INIT loops, then START. */
    void start(int initLoops) {
        r.parts.gamepads.script.buttons[0] = GamepadInputs.RIGHT_STICK_BUTTON; // the crew confirms the zeros and the pre-loads
        r.loops(initLoops);
        r.parts.gamepads.script.buttons[0] = 0;
        r.phase(MatchInputs.Phase.RUNNING);
    }

    boolean before(double matchTimeS) {
        return src.matchTimeS() < matchTimeS && r.loopCount() < 20000;
    }

    /** How far the believed pose is from the start (m). */
    double movedM() {
        RobotState s = r.robot.state();
        return Math.hypot(s.xM - PlanField.START_X, s.yM - PlanField.START_Y);
    }

    /** {x, y, travel heading} where the plan is first {@code distM} from its start in an empty world, or null. */
    static double[] lanePoint(int seed, double distM) {
        AutoRig a = new AutoRig(seed, new TuningShadow(), WorldStep.NONE);
        a.start(100);
        while (a.before(30.0)) {
            a.r.loop();
            if (a.movedM() >= distM) {
                RobotState s = a.r.robot.state();
                return new double[] {s.xM, s.yM, Math.atan2(s.vyMPerS, s.vxMPerS)};
            }
        }
        return null;
    }
}
