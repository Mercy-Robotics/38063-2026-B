package org.firstinspires.ftc.fieldlab;

import com.kinetic.Kinetic;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

/**
 * The Driver Station screen of every FieldLab card (M2-PLAN.md 4.2; TEST-PLAN.md 8.1): the first line is always
 * {@link #BANNER}, then the card, the guard's line, the step, the progress, the file being written, and the card's own
 * lines. The same card, step, progress, and file go to the Kinetic topics {@code FieldLab/*} (cheap value writes; a
 * Kinetic recording gets a mark on each step change). Pure line building; {@link #render(Telemetry)} is the thin adapter.
 */
public final class FieldLabScreen {
    /** The first line of every FieldLab screen. */
    public static final String BANNER = "FIELDLAB, NOT FOR MATCHES";

    public static final String TOPIC_CARD = "FieldLab/Card";
    public static final String TOPIC_STEP = "FieldLab/Step";
    public static final String TOPIC_PROGRESS = "FieldLab/Progress";
    public static final String TOPIC_FILE = "FieldLab/File";
    public static final String TOPIC_STATE = "FieldLab/State";

    private final String card;
    private String guardLine = "";
    private String step = "";
    private String progress = "";
    private String file = "";
    private final List<String> extra = new ArrayList<>();
    private String publishedStep;

    /** @param card the OpMode name, for example "FL-01 Hub Costs" */
    public FieldLabScreen(String card) {
        this.card = card;
    }

    public String card() {
        return card;
    }

    public FieldLabScreen guard(String line) {
        guardLine = line == null ? "" : line;
        return this;
    }

    public FieldLabScreen step(String s) {
        step = s == null ? "" : s;
        return this;
    }

    public FieldLabScreen progress(String p) {
        progress = p == null ? "" : p;
        return this;
    }

    public FieldLabScreen file(String f) {
        file = f == null ? "" : f;
        return this;
    }

    /** Clears the card's own lines (call once per screen refresh, then add them). */
    public FieldLabScreen clear() {
        extra.clear();
        return this;
    }

    public FieldLabScreen line(String text) {
        extra.add(text == null ? "" : text);
        return this;
    }

    public String step() {
        return step;
    }

    /** Every line in order; the first is always {@link #BANNER}. */
    public List<String> lines() {
        List<String> out = new ArrayList<>();
        out.add(BANNER);
        out.add(card);
        if (!guardLine.isEmpty()) {
            out.add(guardLine);
        }
        if (!step.isEmpty()) {
            out.add("Step: " + step);
        }
        if (!progress.isEmpty()) {
            out.add("Progress: " + progress);
        }
        if (!file.isEmpty()) {
            out.add("File: " + file);
        }
        out.addAll(extra);
        return out;
    }

    /** Shows the lines on the Driver Station and publishes the card topics. */
    public void render(Telemetry telemetry) {
        if (telemetry != null) {
            for (String l : lines()) {
                telemetry.addLine(l);
            }
            telemetry.update();
        }
        publish();
    }

    /** The Kinetic topics (no tunables; FieldLab never saves any). */
    public void publish() {
        Kinetic.put(TOPIC_CARD, card);
        Kinetic.put(TOPIC_STEP, step);
        Kinetic.put(TOPIC_PROGRESS, progress);
        Kinetic.put(TOPIC_FILE, file);
        Kinetic.put(TOPIC_STATE, guardLine);
        if (!step.equals(publishedStep)) {
            publishedStep = step;
            if (!step.isEmpty()) {
                Kinetic.mark(card + ": " + step);
            }
        }
    }
}
