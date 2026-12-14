package org.firstinspires.ftc.teamcode.auto.routes;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.math.Pose2;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * One AUTO route: an id, a title, a description, and its steps, authored in the RED frame (same structure as the team 38063
 * route library's AutoRoute: builder, forAlliance half turn, menu id). Pure Java.
 */
@PortedFrom("skeleton:logic/auto/AutoRoute.java")
public final class AutoRoute {
    private final String id;
    private final String title;
    private final String description;
    private final boolean placeholder;
    private final Alliance alliance;
    private final List<Step> steps;

    private AutoRoute(String id, String title, String description, boolean placeholder, Alliance alliance,
                      List<Step> steps) {
        this.id = id;
        this.title = title;
        this.description = description;
        this.placeholder = placeholder;
        this.alliance = alliance;
        this.steps = Collections.unmodifiableList(new ArrayList<>(steps));
    }

    public String id() {
        return id;
    }

    public String title() {
        return title;
    }

    public String description() {
        return description;
    }

    /** True while the poses and timings are placeholders (not driven on a field yet). */
    public boolean placeholder() {
        return placeholder;
    }

    public Alliance alliance() {
        return alliance;
    }

    public List<Step> steps() {
        return steps;
    }

    public Step step(int i) {
        return steps.get(i);
    }

    public int size() {
        return steps.size();
    }

    public Pose2 startPose() {
        return steps.isEmpty() ? null : steps.get(0).pose();
    }

    /** True if any step is of this kind. */
    public boolean has(StepKind kind) {
        for (Step s : steps) {
            if (s.kind() == kind) {
                return true;
            }
        }
        return false;
    }

    /** This route for an alliance (BLUE = half turn of every pose). */
    public AutoRoute forAlliance(Alliance target) {
        if (target == alliance) {
            return this;
        }
        List<Step> out = new ArrayList<>();
        for (Step s : steps) {
            out.add(s.forAlliance(Alliance.BLUE));
        }
        return new AutoRoute(id, title, description, placeholder, target, out);
    }

    public static Builder builder(String id) {
        return new Builder(id);
    }

    /** Builds a RED-frame route; the first step must be START. */
    public static final class Builder {
        private final String id;
        private String title = "";
        private String description = "";
        private boolean placeholder = true;
        private final List<Step> steps = new ArrayList<>();

        Builder(String id) {
            this.id = id;
        }

        public Builder title(String t) {
            title = t;
            return this;
        }

        public Builder description(String d) {
            description = d;
            return this;
        }

        public Builder placeholder(boolean p) {
            placeholder = p;
            return this;
        }

        public Builder step(Step s) {
            steps.add(s);
            return this;
        }

        public AutoRoute build() {
            if (steps.isEmpty() || steps.get(0).kind() != StepKind.START) {
                throw new IllegalStateException(id + ": the first step must be START");
            }
            for (int i = 1; i < steps.size(); i++) {
                if (steps.get(i).kind() == StepKind.START) {
                    throw new IllegalStateException(id + ": only one START");
                }
            }
            return new AutoRoute(id, title, description, placeholder, Alliance.RED, steps);
        }
    }
}
