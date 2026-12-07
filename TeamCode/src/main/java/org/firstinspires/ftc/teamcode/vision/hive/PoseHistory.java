package org.firstinspires.ftc.teamcode.vision.hive;

/**
 * Recent robot pose and turret angle, so a camera frame taken some milliseconds ago is placed where the robot and
 * turret WERE when it was exposed (latency correction). Pure logic, fixed-size ring buffer, linear interpolation.
 */
public final class PoseHistory {
    private final double[] t, x, y, h, turret;
    private int n, head;

    public PoseHistory(int capacity) {
        t = new double[capacity]; x = new double[capacity]; y = new double[capacity]; h = new double[capacity]; turret = new double[capacity];
    }

    public void add(double timeSec, double robotX, double robotY, double headingDeg, double turretDeg) {
        if (n > 0 && timeSec <= t[(head - 1 + t.length) % t.length]) return;
        t[head] = timeSec; x[head] = robotX; y[head] = robotY; h[head] = headingDeg; turret[head] = turretDeg;
        head = (head + 1) % t.length;
        if (n < t.length) n++;
    }

    /** {x, y, headingDeg, turretDeg} at time, or null if outside the buffer (more than its span ago or in the future). */
    public double[] at(double timeSec) {
        if (n == 0) return null;
        int newest = (head - 1 + t.length) % t.length, oldest = (head - n + t.length) % t.length;
        if (timeSec > t[newest] + 0.03 || timeSec < t[oldest]) return null;
        if (timeSec >= t[newest]) return new double[]{x[newest], y[newest], h[newest], turret[newest]};
        for (int k = 1; k < n; k++) {
            int b = (head - k + t.length) % t.length, a = (b - 1 + t.length) % t.length;
            if (t[a] <= timeSec && timeSec <= t[b]) {
                double f = t[b] > t[a] ? (timeSec - t[a]) / (t[b] - t[a]) : 0;
                double dh = h[b] - h[a];
                dh -= 360 * Math.round(dh / 360);
                return new double[]{x[a] + f * (x[b] - x[a]), y[a] + f * (y[b] - y[a]), h[a] + f * dh, turret[a] + f * (turret[b] - turret[a])};
            }
        }
        return null;
    }

    public void clear() { n = 0; head = 0; }
}
