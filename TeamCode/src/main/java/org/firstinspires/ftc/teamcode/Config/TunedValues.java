package org.firstinspires.ftc.teamcode.Config;

import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.lang.reflect.Field;
import java.util.Date;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;

/**
 * Saves the numbers "Shooter: Auto Tune" measured to a file on the Control Hub, and loads them
 * back into FlywheelConfig the first time a shooter OpMode starts after the app launches.
 * Nobody has to copy numbers by hand.
 *
 * Load happens ONCE per app launch, so values you change live in FTC Dashboard are not
 * overwritten when you switch OpModes. Set USE_SAVED_TUNING = false to ignore the file.
 * Every save is also appended to shooter_tuning_history.csv so you can see drift over time
 * (a kV that keeps creeping up = something wearing).
 */
public final class TunedValues {
    public static final String DIR = "/sdcard/FIRST/shooter_logs";
    public static final String FILE = DIR + "/shooter_tuning.properties";
    public static final String HISTORY = DIR + "/shooter_tuning_history.csv";

    private static boolean loaded = false;
    private static String status = "not loaded yet";

    private TunedValues() {}

    public static synchronized void loadOnce() {
        if (loaded) return;
        loaded = true;
        if (!FlywheelConfig.USE_SAVED_TUNING) { status = "USE_SAVED_TUNING is off"; return; }
        File f = new File(FILE);
        if (!f.exists()) { status = "no saved tuning file (values come from FlywheelConfig)"; return; }
        Properties p = new Properties();
        try (FileReader r = new FileReader(f)) {
            p.load(r);
            int n = 0;
            for (String key : p.stringPropertyNames()) {
                if (key.startsWith("_")) continue; // metadata
                if (set(key, p.getProperty(key))) n++;
            }
            status = "loaded " + n + " values from Auto Tune (" + p.getProperty("_saved", "?") + ")";
        } catch (Exception e) {
            status = "could not read saved tuning: " + e.getMessage();
        }
    }

    /** Saves values (field name -> value), and applies them to FlywheelConfig right away. */
    public static synchronized String save(Map<String, Double> values) {
        Properties p = new Properties();
        String when = new Date().toString();
        p.setProperty("_saved", when);
        StringBuilder hdr = new StringBuilder("saved"), row = new StringBuilder(when.replace(',', ' '));
        for (Map.Entry<String, Double> e : values.entrySet()) {
            String v = String.format(Locale.US, "%.6g", e.getValue());
            p.setProperty(e.getKey(), v);
            set(e.getKey(), v);
            hdr.append(',').append(e.getKey());
            row.append(',').append(v);
        }
        try {
            new File(DIR).mkdirs();
            try (FileWriter w = new FileWriter(FILE)) { p.store(w, "Written by Shooter: Auto Tune"); }
            File hist = new File(HISTORY);
            boolean fresh = !hist.exists();
            try (FileWriter w = new FileWriter(hist, true)) {
                if (fresh) w.write(hdr + "\n");
                w.write(row + "\n");
            }
            loaded = true;
            status = "saved " + values.size() + " values (" + when + ")";
        } catch (Exception e) {
            status = "SAVE FAILED: " + e.getMessage();
        }
        return status;
    }

    public static String getStatus() { return status; }

    private static boolean set(String name, String value) {
        try {
            Field f = FlywheelConfig.class.getField(name);
            if (f.getType() == double.class) f.setDouble(null, Double.parseDouble(value));
            else if (f.getType() == int.class) f.setInt(null, (int) Math.round(Double.parseDouble(value)));
            else if (f.getType() == boolean.class) f.setBoolean(null, Double.parseDouble(value) != 0);
            else return false;
            return true;
        } catch (Exception e) {
            return false; // unknown key (e.g. from an older version): ignore
        }
    }
}
