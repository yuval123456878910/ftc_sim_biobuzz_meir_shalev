package org.firstinspires.ftc.teamcode.desktop;

import org.firstinspires.ftc.teamcode.controller.PS5Button;
import org.firstinspires.ftc.teamcode.controller.PS5State;

/**
 * Prints the controller input to the terminal while it changes:
 *   Input: L-stick x=+0.82 y=+0.05 | R-stick x=+0.00 y=+0.00 | L2=0.00 R2=0.00 | held: CROSS
 * Button changes print right away. Stick / trigger movement prints at most 10 times a second,
 * and only when something moved more than {@link #MIN_CHANGE}, so a resting controller is quiet.
 */
final class ConsoleInputPrinter {

    private static final double MIN_CHANGE = 0.05;
    private static final long MIN_INTERVAL_NANOS = 100_000_000L;

    private PS5State lastPrinted;
    private long lastPrintNanos;

    void update(PS5State state) {
        if (!state.connected) {
            lastPrinted = null; // print the first reading again after reconnecting
            return;
        }
        long now = System.nanoTime();
        if (lastPrinted != null && !buttonsChanged(state)) {
            if (!analogChanged(state) || now - lastPrintNanos < MIN_INTERVAL_NANOS) return;
        }
        System.out.println("Input: " + state);
        lastPrinted = state;
        lastPrintNanos = now;
    }

    private boolean buttonsChanged(PS5State state) {
        for (PS5Button button : PS5Button.values()) {
            if (state.isDown(button) != lastPrinted.isDown(button)) return true;
        }
        return false;
    }

    private boolean analogChanged(PS5State state) {
        return moved(state.leftStickX, lastPrinted.leftStickX)
                || moved(state.leftStickY, lastPrinted.leftStickY)
                || moved(state.rightStickX, lastPrinted.rightStickX)
                || moved(state.rightStickY, lastPrinted.rightStickY)
                || moved(state.l2, lastPrinted.l2)
                || moved(state.r2, lastPrinted.r2);
    }

    private static boolean moved(double now, double before) {
        return Math.abs(now - before) > MIN_CHANGE;
    }
}
