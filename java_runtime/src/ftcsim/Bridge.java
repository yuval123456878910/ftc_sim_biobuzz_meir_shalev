package ftcsim;

import com.qualcomm.robotcore.hardware.Gamepad;

import java.io.*;
import java.nio.charset.StandardCharsets;

/** Line protocol to the Python simulator over stdin/stdout. One request, one reply. */
public final class Bridge {
    private static PrintStream out;
    private static BufferedReader in;
    public static double time = 0;
    public static boolean started = false, stopRequested = false;
    /** LinearOpModes only: code that loops without opModeIsActive()/sleep()/idle() still lets time pass. */
    public static boolean autoSync = false;
    private static int callsSinceSync = 0;
    public static final Gamepad gamepad1 = new Gamepad(), gamepad2 = new Gamepad();

    static void init() {
        out = new PrintStream(new FileOutputStream(FileDescriptor.out), true, StandardCharsets.UTF_8);
        in = new BufferedReader(new InputStreamReader(System.in, StandardCharsets.UTF_8));
        System.setOut(System.err);          // user println() must not corrupt the protocol
    }

    static String esc(Object o) {
        return String.valueOf(o).replace("\t", " ").replace("\r", "").replace("\n", "\u001f");
    }

    public static synchronized String call(String... parts) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < parts.length; i++) {
            if (i > 0) sb.append('\t');
            sb.append(esc(parts[i]));
        }
        out.println(sb);
        String reply;
        try {
            reply = in.readLine();
        } catch (IOException e) {
            throw new StopException();
        }
        if (reply == null) throw new StopException();
        if (reply.startsWith("E\t")) throw new IllegalArgumentException(reply.substring(2).replace('\u001f', '\n'));
        if (reply.startsWith("K")) throw new StopException();   // simulator killed us
        return reply.length() > 2 ? reply.substring(2) : "";
    }

    /** Counts calls that don't advance time; a long busy-wait gets one physics step every 200 calls. */
    public static void poll() {
        if (autoSync && ++callsSinceSync >= 200) sync();
    }

    public static void requestStop() {
        call("Q");
        stopRequested = true;
    }

    /** Device call. */
    public static String dev(String kind, String name, String method, Object... args) {
        poll();
        String[] p = new String[4 + args.length];
        p[0] = "D"; p[1] = kind; p[2] = name; p[3] = method;
        for (int i = 0; i < args.length; i++) p[4 + i] = String.valueOf(args[i]);
        return call(p);
    }

    public static double num(String s) {
        return s.isEmpty() ? 0 : Double.parseDouble(s);
    }

    /** Hand control to the simulator for one physics step. */
    public static void sync() {
        callsSinceSync = 0;
        apply(call("S"));
        SimVision.tickProcessors();
    }

    /** Current time/flags/gamepads without waiting for a physics step (used once at startup). */
    public static void hello() {
        apply(call("T"));
    }

    private static void apply(String r) {
        String[] f = r.split("\t", -1);
        time = Double.parseDouble(f[0]);
        started = f[1].equals("1");
        stopRequested = f[2].equals("1");
        gamepad1.update(f[3]);
        gamepad2.update(f[4]);
    }

    public static void telemetry(java.util.List<String> lines) {
        StringBuilder sb = new StringBuilder();
        for (String l : lines) {
            if (sb.length() > 0) sb.append('\u001f');
            sb.append(l.replace("\n", "\u001f"));
        }
        call("L", sb.toString());
        poll();
    }

    public static class StopException extends RuntimeException {
        public StopException() { super("OpMode stopped by the simulator"); }
    }
}
