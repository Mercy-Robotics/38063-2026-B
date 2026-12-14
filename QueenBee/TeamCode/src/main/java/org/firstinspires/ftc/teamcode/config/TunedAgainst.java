package org.firstinspires.ftc.teamcode.config;

import java.lang.annotation.Documented;
import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * Geometry stamp on a {@link QbTuning} field (CONFIG-GEN.md 10.4): the value was tuned for one CAD geometry. {@code stamp}
 * names a group in {@code tools/qbdata/stamps.json} (for example {@code "VISOR_POSITIONS"}); {@code value} is the
 * {@code QbConfig.Meta.STAMP_<group>} hash the field was tuned against. When the CAD changes a value in the group, emit
 * writes a new hash and {@code config/TunedAgainstTest} fails until the field is re-tuned and the stamp updated.
 * <p>
 * Kept at run time so the test can read it by reflection. Pure Java; costs nothing on the loop path.
 */
@Documented
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.FIELD)
public @interface TunedAgainst {
    /** The stamp group, a {@code QbConfig.Meta.STAMP_<group>} suffix. */
    String stamp();

    /** The 8-hex-digit stamp the field was tuned against. */
    String value();
}
