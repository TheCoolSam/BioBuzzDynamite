package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Tells pollen from nectar with one REV Color Sensor V3, from taught examples. Pure logic, no SDK.
 *
 * <p>Colour is judged by chroma (each channel's share of r+g+b), so brightness and distance matter much
 * less. Each taught colour is one "class" (for example pollen, red nectar, blue nectar); several classes may
 * share a ball type. A reading is classified to the nearest class only when it is clearly closer to it than
 * to any class of the other ball type; otherwise the answer is null (unknown).
 *
 * <p>Presence comes from the sensor's distance reading: a ball is present when the distance is below
 * {@link #presentBelowMm()}, which teaching puts halfway between the empty reading and the farthest
 * reading seen with a ball.
 */
public final class BallColorClassifier {
    /** One reading. r, g, b are the sensor's normalized colours (any common scale); distance in mm. */
    public static final class Sample {
        public final double r, g, b, distanceMm;
        public Sample(double r, double g, double b, double distanceMm) {
            this.r = r; this.g = g; this.b = b; this.distanceMm = distanceMm;
        }
        boolean valid() {
            return Double.isFinite(r) && Double.isFinite(g) && Double.isFinite(b) && r >= 0 && g >= 0 && b >= 0 && r + g + b > 1e-9;
        }
        double cr() { return r / (r + g + b); }
        double cg() { return g / (r + g + b); }
    }

    private static final class ColorClass {
        final String name; final BallType type; final double cr, cg, spread;
        ColorClass(String name, BallType type, double cr, double cg, double spread) {
            this.name = name; this.type = type; this.cr = cr; this.cg = cg; this.spread = spread;
        }
        double dist(Sample s) { return Math.hypot(s.cr() - cr, s.cg() - cg); }
    }

    /** A ball must read at least this much closer than the empty path. */
    public static final double CLEAR_MM = 5;
    /** Minimum chroma spread so one perfectly repeatable teach sample does not make the class razor thin. */
    public static final double MIN_SPREAD = 0.015;
    /** The nearest class must be this much closer than the nearest class of the other type. */
    public static final double MARGIN_RATIO = 0.6;
    /** A reading farther than this many spreads (plus MIN_SPREAD) from every class is unknown. */
    public static final double MAX_SPREADS = 4.0;

    private final List<ColorClass> classes;
    private final double presentBelowMm;

    private BallColorClassifier(List<ColorClass> classes, double presentBelowMm) {
        this.classes = Collections.unmodifiableList(new ArrayList<ColorClass>(classes));
        this.presentBelowMm = presentBelowMm;
    }

    /** Collects teach samples, then {@link #build()} makes the classifier. */
    public static final class Teacher {
        private final List<String> names = new ArrayList<String>();
        private final List<BallType> types = new ArrayList<BallType>();
        private final List<List<Sample>> samples = new ArrayList<List<Sample>>();
        private final List<Double> empty = new ArrayList<Double>();

        /** A reading with no ball in front of the sensor. */
        public void addEmpty(double distanceMm) { if (Double.isFinite(distanceMm)) empty.add(distanceMm); }

        /** A reading of a known ball. The class name groups samples (e.g. "pollen", "nectar red"). */
        public void add(String className, BallType type, Sample s) {
            if (className == null || type == null || s == null || !s.valid()) return;
            int i = names.indexOf(className);
            if (i < 0) { names.add(className); types.add(type); samples.add(new ArrayList<Sample>()); i = names.size() - 1; }
            if (types.get(i) != type) throw new IllegalArgumentException("Class " + className + " already has another ball type");
            samples.get(i).add(s);
        }

        public int count(String className) {
            int i = names.indexOf(className);
            return i < 0 ? 0 : samples.get(i).size();
        }

        /** Typical (median) empty distance, NaN before any empty reading. One odd reading does not move it. */
        public double emptyMm() {
            if (empty.isEmpty()) return Double.NaN;
            List<Double> sorted = new ArrayList<Double>(empty);
            Collections.sort(sorted);
            return sorted.get(sorted.size() / 2);
        }

        /** False when this reading looks like no ball was there. Such samples are ignored. */
        public boolean looksLikeBall(Sample s) {
            return s != null && s.distanceMm < emptyMm() - CLEAR_MM;
        }

        public BallColorClassifier build() { return build(true); }

        /** needNectar = false for a pollen-only event: empty + pollen samples are enough. */
        public BallColorClassifier build(boolean needNectar) {
            if (empty.isEmpty()) throw new IllegalStateException("Record the empty reading first");
            List<ColorClass> out = new ArrayList<ColorClass>();
            double farthestBall = 0;
            boolean pollen = false, nectar = false;
            for (int i = 0; i < names.size(); i++) {
                List<Sample> list = new ArrayList<Sample>();
                double nearest = Double.POSITIVE_INFINITY;
                for (Sample s : samples.get(i)) {
                    if (looksLikeBall(s)) list.add(s);
                    nearest = Math.min(nearest, s.distanceMm);
                }
                if (list.isEmpty()) throw new IllegalStateException(String.format(Locale.US,
                        "Empty reads %.0f mm and %s reads %.0f mm: not clearly different. Hold the ball closer to the sensor.", emptyMm(), names.get(i), nearest));
                if (list.size() < 2) throw new IllegalStateException("Teach at least 2 good samples of " + names.get(i));
                double sr = 0, sg = 0;
                for (Sample s : list) { sr += s.cr(); sg += s.cg(); }
                sr /= list.size(); sg /= list.size();
                double var = 0;
                for (Sample s : list) {
                    var += Math.pow(s.cr() - sr, 2) + Math.pow(s.cg() - sg, 2);
                    if (Double.isFinite(s.distanceMm)) farthestBall = Math.max(farthestBall, s.distanceMm);
                }
                double spread = Math.max(MIN_SPREAD, Math.sqrt(var / list.size()));
                out.add(new ColorClass(names.get(i), types.get(i), sr, sg, spread));
                if (types.get(i) == BallType.POLLEN) pollen = true; else nectar = true;
            }
            if (!pollen) throw new IllegalStateException("Teach the pollen ball (at least 2 samples)");
            if (needNectar && !nectar) throw new IllegalStateException("Teach both pollen and nectar");
            for (int a = 0; a < out.size(); a++) for (int b = 0; b < out.size(); b++) {
                ColorClass x = out.get(a), y = out.get(b);
                if (x.type == y.type) continue;
                double gap = Math.hypot(x.cr - y.cr, x.cg - y.cg);
                if (gap < 2 * (x.spread + y.spread)) throw new IllegalStateException(String.format(Locale.US,
                        "%s and %s look too alike to the sensor (gap %.3f). Re-teach closer to the sensor or in steadier light.", x.name, y.name, gap));
            }
            return new BallColorClassifier(out, (emptyMm() + farthestBall) / 2);
        }
    }

    public double presentBelowMm() { return presentBelowMm; }

    public boolean present(Sample s) {
        return s != null && Double.isFinite(s.distanceMm) && s.distanceMm < presentBelowMm;
    }

    /** POLLEN, NECTAR, or null when the reading is not clearly one of them (or no ball is present). */
    public BallType classify(Sample s) {
        if (!present(s) || !s.valid()) return null;
        ColorClass best = null;
        double bestD = Double.POSITIVE_INFINITY;
        for (ColorClass c : classes) {
            double d = c.dist(s);
            if (d < bestD) { bestD = d; best = c; }
        }
        if (best == null || bestD > MAX_SPREADS * best.spread + MIN_SPREAD) return null;
        double other = Double.POSITIVE_INFINITY;
        for (ColorClass c : classes) if (c.type != best.type) other = Math.min(other, c.dist(s));
        return bestD < MARGIN_RATIO * other ? best.type : null;
    }

    /** Text form for saving: one line per class plus the presence threshold. */
    public String toText() {
        StringBuilder sb = new StringBuilder();
        sb.append(String.format(Locale.US, "presentBelowMm=%.4f%n", presentBelowMm));
        for (ColorClass c : classes)
            sb.append(String.format(Locale.US, "class=%s;%s;%.6f;%.6f;%.6f%n", c.name.replace(';', ' '), c.type, c.cr, c.cg, c.spread));
        return sb.toString();
    }

    public static BallColorClassifier fromText(String text) {
        if (text == null) throw new IllegalArgumentException("No colour calibration");
        double present = Double.NaN;
        List<ColorClass> list = new ArrayList<ColorClass>();
        for (String line : text.split("\\r?\\n")) {
            line = line.trim();
            if (line.startsWith("presentBelowMm=")) present = Double.parseDouble(line.substring(15));
            else if (line.startsWith("class=")) {
                String[] p = line.substring(6).split(";");
                if (p.length != 5) throw new IllegalArgumentException("Bad colour class line: " + line);
                list.add(new ColorClass(p[0], BallType.valueOf(p[1]), Double.parseDouble(p[2]), Double.parseDouble(p[3]), Double.parseDouble(p[4])));
            }
        }
        boolean pollen = false, nectar = false;
        for (ColorClass c : list) { if (c.type == BallType.POLLEN) pollen = true; else nectar = true; }
        if (!(present > 0) || !pollen || !nectar) throw new IllegalArgumentException("Colour calibration incomplete");
        return new BallColorClassifier(list, present);
    }

    public String describe() {
        StringBuilder sb = new StringBuilder(String.format(Locale.US, "ball present below %.0f mm", presentBelowMm));
        for (ColorClass c : classes) sb.append(String.format(Locale.US, " | %s (%s)", c.name, c.type));
        return sb.toString();
    }
}
