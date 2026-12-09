package org.firstinspires.ftc.teamcode.setup;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * What "Tune: Everything" has finished, kept across restarts (biobuzz_tune_progress.txt), plus the touchpad
 * directions. Pure logic: no hardware.
 */
public final class TuneProgress {
    public static final String FILE = "biobuzz_tune_progress.txt";

    /** step id -> "done" or "skipped". */
    private final Map<String, String> status = new LinkedHashMap<String, String>();
    /** step id -> one line of what came out (shown in INIT). */
    private final Map<String, String> notes = new LinkedHashMap<String, String>();
    public int padXSign = 1, padYSign = 1;
    public boolean padChecked;

    public boolean done(String id) { return "done".equals(status.get(id)); }
    public boolean skipped(String id) { return "skipped".equals(status.get(id)); }
    public void markDone(String id, String note) { status.put(id, "done"); if (note != null) notes.put(id, clean(note)); }
    public void markSkipped(String id) { if (!done(id)) status.put(id, "skipped"); }
    public void forget(String id) { status.remove(id); notes.remove(id); }
    public void forgetAll() { status.clear(); notes.clear(); }
    public String note(String id) { String n = notes.get(id); return n == null ? "" : n; }

    /**
     * The next step to run from index {@code from}: the first one that is not done, not already OK by its own saved
     * file ({@code savedOk}), or that the driver asked to redo. -1 = nothing left.
     */
    public static int next(int from, String[] ids, boolean[] savedOk, boolean[] redo, TuneProgress p) {
        for (int i = Math.max(0, from); i < ids.length; i++) {
            if (redo != null && redo[i]) return i;
            if (p.done(ids[i]) || savedOk != null && savedOk[i]) continue;
            return i;
        }
        return -1;
    }

    public String toText() {
        StringBuilder b = new StringBuilder();
        b.append("padXSign=").append(padXSign).append('\n');
        b.append("padYSign=").append(padYSign).append('\n');
        b.append("padChecked=").append(padChecked).append('\n');
        for (Map.Entry<String, String> e : status.entrySet()) b.append("step.").append(e.getKey()).append('=').append(e.getValue()).append('\n');
        for (Map.Entry<String, String> e : notes.entrySet()) b.append("note.").append(e.getKey()).append('=').append(e.getValue()).append('\n');
        return b.toString();
    }

    public static TuneProgress fromText(String text) {
        TuneProgress p = new TuneProgress();
        if (text == null) return p;
        for (String line : text.split("\\r?\\n")) {
            int eq = line.indexOf('=');
            if (eq <= 0) continue;
            String k = line.substring(0, eq).trim(), v = line.substring(eq + 1).trim();
            try {
                if (k.equals("padXSign")) p.padXSign = Integer.parseInt(v) < 0 ? -1 : 1;
                else if (k.equals("padYSign")) p.padYSign = Integer.parseInt(v) < 0 ? -1 : 1;
                else if (k.equals("padChecked")) p.padChecked = Boolean.parseBoolean(v);
                else if (k.startsWith("step.") && (v.equals("done") || v.equals("skipped"))) p.status.put(k.substring(5), v);
                else if (k.startsWith("note.")) p.notes.put(k.substring(5), v);
            } catch (NumberFormatException ignored) { }
        }
        return p;
    }

    public String describe(String id) {
        return done(id) ? "done" + (note(id).isEmpty() ? "" : ": " + note(id)) : skipped(id) ? "skipped" : "to do";
    }

    private static String clean(String s) { return s.replace('\n', ' ').replace('\r', ' ').trim(); }

    @Override public String toString() { return String.format(Locale.US, "%d steps recorded", status.size()); }
}
