package ftcsim;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.io.*;
import java.lang.reflect.Modifier;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.*;
import java.util.*;

/** java ftcsim.Main list <classesDir>        -> prints the OpModes found
 *  java ftcsim.Main run  <classesDir> <class> -> runs one OpMode against the simulator */
public final class Main {
    public static void main(String[] args) throws Exception {
        File dir = new File(args[1]);
        URLClassLoader loader = new URLClassLoader(new URL[]{dir.toURI().toURL()}, Main.class.getClassLoader());
        if (args[0].equals("list")) list(dir, loader);
        else run(loader, args[2]);
    }

    static void list(File dir, ClassLoader loader) throws IOException {
        Path root = dir.toPath();
        List<Path> files = new ArrayList<>();
        try (var s = Files.walk(root)) { s.filter(p -> p.toString().endsWith(".class")).forEach(files::add); }
        Collections.sort(files);
        for (Path p : files) {
            String cn = root.relativize(p).toString().replace(File.separatorChar, '.');
            cn = cn.substring(0, cn.length() - 6);
            try {
                Class<?> c = Class.forName(cn, false, loader);
                if (!OpMode.class.isAssignableFrom(c) || Modifier.isAbstract(c.getModifiers())) continue;
                boolean disabled = c.isAnnotationPresent(Disabled.class);
                Autonomous a = c.getAnnotation(Autonomous.class);
                TeleOp t = c.getAnnotation(TeleOp.class);
                if (a == null && t == null) continue;
                String kind = a != null ? "auto" : "teleop";
                String name = a != null ? a.name() : t.name();
                if (name.isEmpty()) name = c.getSimpleName();
                String group = a != null ? a.group() : t.group();
                String pre = a != null ? a.preselectTeleOp() : "";
                String src = c.getSimpleName();
                Class<?> top = c;
                while (top.getEnclosingClass() != null) top = top.getEnclosingClass();
                System.out.println("OP\t" + cn + "\t" + kind + "\t" + name + "\t" + group + "\t" + pre + "\t"
                        + (disabled ? 1 : 0) + "\t" + top.getSimpleName() + ".java");
            } catch (Throwable e) {
                System.out.println("ERR\t" + cn + "\t" + e);
            }
        }
    }

    static void run(ClassLoader loader, String className) {
        Bridge.init();
        int code = 0;
        try {
            Bridge.hello();
            Class<?> c = Class.forName(className, true, loader);
            OpMode op = (OpMode) c.getDeclaredConstructor().newInstance();
            op.hardwareMap = new HardwareMap();
            op.telemetry = new SimTelemetry();
            op.gamepad1 = Bridge.gamepad1;
            op.gamepad2 = Bridge.gamepad2;
            op.internalRun();
        } catch (Bridge.StopException e) {
            // normal: the simulator stopped us
        } catch (Throwable e) {
            Throwable t = e;
            if (t instanceof java.lang.reflect.InvocationTargetException && t.getCause() != null) t = t.getCause();
            if (!(t instanceof Bridge.StopException)) {
                StringWriter sw = new StringWriter();
                t.printStackTrace(new PrintWriter(sw));
                try { Bridge.call("X", sw.toString()); } catch (Throwable ignored) { }
                code = 1;
            }
        }
        try { Bridge.call("F"); } catch (Throwable ignored) { }
        System.exit(code);
    }
}
