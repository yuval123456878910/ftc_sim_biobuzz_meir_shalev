package com.acmerobotics.dashboard.config;

import java.lang.annotation.*;

/** FTC Dashboard's @Config is accepted (and ignored) so team code compiles unchanged. */
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.TYPE)
public @interface Config {
    String value() default "";
}
