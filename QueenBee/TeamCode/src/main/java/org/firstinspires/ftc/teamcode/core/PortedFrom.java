package org.firstinspires.ftc.teamcode.core;

import java.lang.annotation.Documented;
import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * Where a class came from (PORT-MAP.md rule P1). {@code value} is {@code "skeleton:<path under the old queenbee package>"}
 * (for example {@code "skeleton:logic/turret/TurretWrap.java"}) or, from M1 on, {@code "<StarterBot path>@f3ea8e6"}.
 * A class whose PORT-MAP.md fate is REPLACE but which is kept for now (a kept class or test still uses it) names the
 * milestone that removes it in {@code retireIn}, for example {@code "M4"}.
 * <p>
 * Kept at run time so {@code arch/PortMapTest} can read it by reflection. Pure Java; costs nothing on the loop path.
 */
@Documented
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.TYPE)
public @interface PortedFrom {
    /** The source path, {@code "skeleton:..."} or {@code "...@f3ea8e6"}. */
    String value();

    /** The milestone that deletes this class ({@code "M1"} to {@code "M9"}), or empty when the class is kept. */
    String retireIn() default "";
}
