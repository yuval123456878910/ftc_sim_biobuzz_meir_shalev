package com.qualcomm.robotcore.util;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

public class ReadWriteFile {
    public static String readFile(File f) {
        try { return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8); } catch (IOException e) { return ""; }
    }
    public static String readFileOrThrow(File f) throws IOException { return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8); }
    public static void writeFile(File f, String s) {
        try { writeFileOrThrow(f, s); } catch (IOException e) { throw new RuntimeException(e); }
    }
    public static void writeFileOrThrow(File f, String s) throws IOException {
        if (f.getParentFile() != null) f.getParentFile().mkdirs();
        Files.write(f.toPath(), s.getBytes(StandardCharsets.UTF_8));
    }
}
