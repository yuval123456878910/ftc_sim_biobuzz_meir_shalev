package org.firstinspires.ftc.ftccommon.external;

import java.lang.annotation.*;

/** Marks a method that adds web pages to the robot. The simulator has no robot web server: never called. */
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.METHOD)
public @interface WebHandlerRegistrar { }
