package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.auto.plan.DetourLegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerService;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * The element-aware AUTO's wiring (AUTONOMY.md 3; lane A owns this file): the superstructure (with the same INIT
 * health lines as TeleOp), the planner service on the PLAN priority of the base's worker (a fresh inline worker when
 * the base has none, which {@code Robot} steps at step 12: the sim and the tests), the {@link AutoDirector}, the
 * {@link TaskExecutor}, the {@link AutoRequestSource} at step 7, the {@link AutoDriveStep} at step 10 with lane C's
 * {@link RuleAvoider} on the world step's robot tracks (AUTONOMY.md 8), and the world step at step 6. The planner's
 * clock is the worker's own ({@code ComputeWorker.nanos}: the wall clock on the robot, the sim's clock once
 * {@code Robot} binds an inline worker to it), so a sim run plans the same way every time. Leg times: the HIVE detour over {@link LegTimes#STRAIGHT} until lane C's leg graph lands. Setup only
 * (allocates).
 */
public final class AutoWiring {
    private AutoWiring() {
    }

    /** The AUTO hooks over {@code base} with {@code world} at step 6. {@code parts} may be null (no health lines). */
    public static RobotHooks hooks(Parts parts, KineticPort kinetic, RobotHooks base, WorldStep world) {
        return hooks(parts, kinetic, base, world, new DetourLegTimes(LegTimes.STRAIGHT));
    }

    /** As {@link #hooks(Parts, KineticPort, RobotHooks, WorldStep)} with the planner's leg times given. */
    public static RobotHooks hooks(Parts parts, KineticPort kinetic, RobotHooks base, WorldStep world, LegTimes legs) {
        KineticPort k = kinetic != null ? kinetic : KineticPort.NONE;
        RobotHooks b = base != null ? base : new RobotHooks();
        TuningShadow shadow = b.tuning;
        if (shadow == null) {
            shadow = new TuningShadow();
            b = b.withTuning(shadow);
        }
        TuningView view = shadow;
        Superstructure sup = new Superstructure(k);
        if (parts != null) {
            HealthReport h = parts.health();
            h.addPitSwitches(shadow);
            h.addShovelV2Placeholder();
            h.addBenchCalibrationPlaceholders(shadow);
            int bench = shadow.slotOf("Shovel.PULL_BENCH_PASSED", 0);
            h.addPullBenchWarning(bench >= 0 && shadow.getBoolean(bench));
            sup.degraded.setFatal(h.hasFatal());
        }
        ComputeWorker worker = b.worker;
        if (worker == null) {
            worker = ComputeWorker.inline(MonotonicClock.INSTANCE);
            b = b.withWorker(worker);
        }
        PlannerConfig cfg = PlannerConfig.from(view);
        PlannerService planner = new PlannerService(worker, worker::nanos, cfg, legs);
        AutoDirector director = new AutoDirector(planner, legs, cfg);
        TaskExecutor exec = new TaskExecutor(cfg);
        DriveGoal goal = new DriveGoal();
        AutoDriveStep drive = new AutoDriveStep(goal, view);
        drive.setAvoidance(new RuleAvoider(view), world);
        AutoRequestSource source = new AutoRequestSource(world, director, exec, goal, sup, drive, k, view);
        return b.withSuperstructure(sup).withRequests(source).withDrive(drive).withWorld(world);
    }
}
