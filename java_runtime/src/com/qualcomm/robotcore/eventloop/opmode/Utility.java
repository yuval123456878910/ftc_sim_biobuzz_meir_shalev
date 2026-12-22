package com.qualcomm.robotcore.eventloop.opmode;

import java.lang.annotation.*;

/** Marks a utility OpMode (exported from Blocks). The simulator compiles it but doesn't list it. */
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.TYPE)
@Documented
public @interface Utility {
    String name() default "";
    String group() default "";
}
