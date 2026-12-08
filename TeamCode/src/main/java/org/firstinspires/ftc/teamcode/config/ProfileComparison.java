package org.firstinspires.ftc.teamcode.config;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Phase 3 R09: compare a CANDIDATE profile with the trusted BASELINE from trials run under the same conditions.
 * It only proposes: the team approves (or rolls back). A candidate is never accepted on too few samples, with more
 * faults, or when it is worse on accuracy, repeatability or overshoot beyond the allowed slack.
 */
public final class ProfileComparison {
    public enum Verdict { ACCEPT, REJECT, NOT_ENOUGH_DATA }

    /** One controlled trial: absolute final error (deg, in, ...), overshoot, settle time, fault flag. */
    public static final class Trial {
        public final double error, overshoot, settleSec;
        public final boolean fault;
        public Trial(double error, double overshoot, double settleSec, boolean fault) { this.error = error; this.overshoot = overshoot; this.settleSec = settleSec; this.fault = fault; }
    }

    public static final class Stats {
        public int n, faults;
        public double meanAbsError, repeatability, meanOvershoot, meanSettleSec;
        public String describe() { return String.format(Locale.US, "n=%d err %.2f rep %.2f os %.2f settle %.2fs faults %d", n, meanAbsError, repeatability, meanOvershoot, meanSettleSec, faults); }
    }

    public static final class Result {
        public Verdict verdict;
        public Stats baseline, candidate;
        public final List<String> reasons = new ArrayList<String>();
    }

    public int minTrials = 10;
    /** Allowed relative slack before "worse" (0.10 = 10%). */
    public double slack = 0.10;

    public static Stats stats(List<Trial> t) {
        Stats s = new Stats();
        double sum = 0, sum2 = 0, os = 0, st = 0;
        int ok = 0;
        for (Trial x : t) {
            s.n++;
            if (x.fault) { s.faults++; continue; }
            ok++;
            sum += Math.abs(x.error); sum2 += x.error;
            os += Math.abs(x.overshoot); st += x.settleSec;
        }
        if (ok > 0) {
            s.meanAbsError = sum / ok; s.meanOvershoot = os / ok; s.meanSettleSec = st / ok;
            double mean = sum2 / ok, v = 0;
            for (Trial x : t) if (!x.fault) v += (x.error - mean) * (x.error - mean);
            s.repeatability = ok > 1 ? Math.sqrt(v / (ok - 1)) : 0;
        }
        return s;
    }

    public Result compare(List<Trial> baseline, List<Trial> candidate) {
        Result r = new Result();
        r.baseline = stats(baseline);
        r.candidate = stats(candidate);
        if (r.candidate.n < minTrials || r.baseline.n < minTrials) {
            r.verdict = Verdict.NOT_ENOUGH_DATA;
            r.reasons.add("need " + minTrials + " trials of each (have " + r.baseline.n + " / " + r.candidate.n + ")");
            return r;
        }
        if (r.candidate.faults > r.baseline.faults) r.reasons.add("more faults (" + r.candidate.faults + " vs " + r.baseline.faults + ")");
        if (worse(r.candidate.meanAbsError, r.baseline.meanAbsError)) r.reasons.add("less accurate");
        if (worse(r.candidate.repeatability, r.baseline.repeatability)) r.reasons.add("less repeatable");
        if (worse(r.candidate.meanOvershoot, r.baseline.meanOvershoot)) r.reasons.add("more overshoot");
        if (worse(r.candidate.meanSettleSec, r.baseline.meanSettleSec)) r.reasons.add("slower to settle");
        r.verdict = r.reasons.isEmpty() ? Verdict.ACCEPT : Verdict.REJECT;
        if (r.verdict == Verdict.ACCEPT) r.reasons.add("not worse on any measure: team may approve");
        return r;
    }

    private boolean worse(double cand, double base) { return cand > base * (1 + slack) + 1e-9; }
}
