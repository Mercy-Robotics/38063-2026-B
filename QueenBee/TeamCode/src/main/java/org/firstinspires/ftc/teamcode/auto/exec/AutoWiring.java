package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.auto.plan.DetourLegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerService;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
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
 * The AUTO's wiring. The planner runs on the base's worker, or on a fresh inline one that {@code Robot} steps (the sim
 * and the tests), and reads that worker's clock, so a sim run plans the same way every time. Setup only.
 */
public final class AutoWiring {
    private AutoWiring() {
    }

    /** The AUTO hooks over {@code base}. {@code parts} may be null (no health lines). */

    public static RobotHooks hooks(Parts parts, KineticPort kinetic, RobotHooks base, WorldStep world) {
        KineticPort k = kinetic != null ? kinetic : KineticPort.NONE;
        RobotHooks b = base != null ? base : new RobotHooks();
        TuningShadow shadow = b.tuning;
        if (shadow == null) {
            shadow = new TuningShadow();
            b = b.withTuning(shadow);
        }
        Superstructure sup = new Superstructure(k);
        if (parts != null) {
            HealthReport h = parts.health();
    h.addConfigLines(shadow);
            sup.degraded.setFatal(h.hasFatal());
        }
        ComputeWorker worker = b.worker;
        if (worker == null) {
            worker = ComputeWorker.inline(MonotonicClock.INSTANCE);
            b = b.withWorker(worker);
        }
        PlannerConfig cfg = PlannerConfig.from(shadow);
        LegTimes legs = new DetourLegTimes(LegTimes.STRAIGHT);
        PlannerService planner = new PlannerService(worker, worker::nanos, cfg, legs);
        AutoDirector director = new AutoDirector(planner, legs, cfg);
        TaskExecutor exec = new TaskExecutor(cfg);
        DriveGoal goal = new DriveGoal();
        AutoDriveStep drive = new AutoDriveStep(goal, shadow);
        drive.setAvoidance(new RuleAvoider(), world);
        AutoRequestSource source = new AutoRequestSource(world, director, exec, goal, sup, drive, k, shadow);
        return b.withSuperstructure(sup).withRequests(source).withDrive(drive).withWorld(world);
    }
}
