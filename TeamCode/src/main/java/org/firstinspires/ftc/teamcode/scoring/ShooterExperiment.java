package org.firstinspires.ftc.teamcode.scoring;

import org.firstinspires.ftc.teamcode.planning.pickup.BallType;

import java.util.Locale;

/**
 * Phase 3 R14: picks the next Setup 8 trial. Bounded and safe: it starts from the validated table value and only
 * explores a small grid around the current best (rpm +-2 steps, hood +-2 steps, never past the safety bounds),
 * choosing the setting with the LEAST data so far (cheap active design) - so the made region's edges get measured and
 * its middle can be found. Repeats are fine: forgiveness needs several shots per setting.
 */
public final class ShooterExperiment {
    public static final class Config {
        public double rpmStep = 75, hoodStep = 0.015;
        /** Never further than this from the table value: rpm fraction and hood. */
        public double maxRpmFraction = 0.10, maxHoodOffset = 0.08;
        public double minRpm = 1000, maxRpm = 6000;
        /** Support (kernel weight) counted as "enough data" at a setting. */
        public double enoughSupport = 3;
    }

    public static final class Next {
        public double rpm = Double.NaN, hood = Double.NaN;
        public String why = "";
        public String describe() { return String.format(Locale.US, "next: %.0f rpm, hood %.3f (%s)", rpm, hood, why); }
    }

    private final Config c;

    public ShooterExperiment(Config c) { this.c = c; }

    public Next next(ShotSurface s, ShotTable t, BallType type, double range, double fallbackRpm, double fallbackHood) {
        Next n = new Next();
        double[] base = t.at(type, range);
        if (base == null) base = new double[]{fallbackRpm, fallbackHood};
        if (!(base[0] > 0) || !Double.isFinite(base[1])) { n.why = "no starting setting (Setup 3 table or bench values)"; return n; }
        // Current best: the most forgiving tested setting near the base, else the base.
        double bestRpm = base[0], bestHood = base[1], bestRel = s.reliability(type, range, base[0], base[1]);
        for (int i = -2; i <= 2; i++) for (int j = -2; j <= 2; j++) {
            double rpm = base[0] + i * c.rpmStep, hood = base[1] + j * c.hoodStep;
            double rel = s.reliability(type, range, rpm, hood);
            if (Double.isFinite(rel) && (!Double.isFinite(bestRel) || rel > bestRel)) { bestRel = rel; bestRpm = rpm; bestHood = hood; }
        }
        if (s.support(type, range, base[0], base[1]) < c.enoughSupport) { n.rpm = base[0]; n.hood = base[1]; n.why = "start from the validated setting"; return n; }
        double least = Double.POSITIVE_INFINITY;
        for (int i = -2; i <= 2; i++) for (int j = -2; j <= 2; j++) {
            double rpm = bestRpm + i * c.rpmStep, hood = bestHood + j * c.hoodStep;
            if (!safe(base, rpm, hood)) continue;
            double sup = s.support(type, range, rpm, hood);
            if (sup < least - 1e-9) { least = sup; n.rpm = rpm; n.hood = hood; }
        }
        if (Double.isNaN(n.rpm)) { n.rpm = bestRpm; n.hood = bestHood; n.why = "repeat the best"; }
        else n.why = least >= c.enoughSupport ? "region well covered: repeat to confirm" : "least-tested setting next to the best region";
        return n;
    }

    boolean safe(double[] base, double rpm, double hood) {
        return rpm >= c.minRpm && rpm <= c.maxRpm && Math.abs(rpm - base[0]) <= c.maxRpmFraction * base[0] + 1e-9
                && hood >= 0 && hood <= 1 && Math.abs(hood - base[1]) <= c.maxHoodOffset + 1e-9;
    }

    /**
     * Proposal to replace the table value at this distance with the surface's most forgiving setting. Only if it is
     * clearly more forgiving AND well supported; the team approves, and the old table stays as last known good.
     */
    public static double[] promote(ShotSurface s, ShotTable t, BallType type, double range, double minGain, double minSupport) {
        double[] base = t.at(type, range);
        if (base == null) return null;
        JointShotOptimizer.Config oc = new JointShotOptimizer.Config();
        JointShotOptimizer o = new JointShotOptimizer(oc, t, s);
        JointShotOptimizer.Request q = new JointShotOptimizer.Request();
        q.type = type; q.rangeIn = range; q.currentRpm = base[0]; q.currentHood = base[1];
        JointShotOptimizer.Plan p = o.plan(q);
        if (p.source != JointShotOptimizer.Source.SURFACE) return null;
        double old = s.reliability(type, range, base[0], base[1]);
        if (!(p.reliability >= (Double.isFinite(old) ? old : 0) + minGain)) return null;
        if (s.support(type, range, p.rpm, p.hood) < minSupport) return null;
        return new double[]{p.rpm, p.hood, p.reliability, Double.isFinite(old) ? old : Double.NaN};
    }
}
