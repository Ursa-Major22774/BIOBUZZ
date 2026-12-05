package org.firstinspires.ftc.teamcode.resources;

import java.util.ArrayDeque;

/** Vision-first aiming; odometry is allowed only after sustained fresh no-tag frames. */
public final class VisionAim {
    private static final long MAX_AGE_MS = 200;
    private static final long LOSS_CONFIRM_MS = 150;
    private static final long UNWIND_REACQUIRE_MS = 350;
    private final ArrayDeque<Sample> history = new ArrayDeque<>();
    private double fieldBearing;
    private long correctionTime = Long.MIN_VALUE;
    private double lastFrame = Double.NaN;
    private double lastSceneFrame = Double.NaN;
    private long lastSceneTime = Long.MIN_VALUE;
    private long missingSince = Long.MIN_VALUE;
    private int missingFrames;
    private long noTagFramesAfter = Long.MIN_VALUE;
    private long captureAfter = Long.MIN_VALUE;
    private static final class Sample {
        final long time;
        final double turret, bearing;
        Sample(long time, double turret, double bearing) {
            this.time = time; this.turret = turret; this.bearing = bearing;
        }
    }
    public void reset() {
        history.clear(); correctionTime = Long.MIN_VALUE; lastFrame = Double.NaN;
        lastSceneFrame = Double.NaN;
        lastSceneTime = missingSince = Long.MIN_VALUE;
        missingFrames = 0;
        noTagFramesAfter = captureAfter = Long.MIN_VALUE;
    }
    /** Do not reuse observations from the turn or immediately fall back when the turn ends. */
    public void beginReacquisition(long now) {
        reset();
        captureAfter = now;
        noTagFramesAfter = now + UNWIND_REACQUIRE_MS;
    }
    /** bearing here is chassis heading, never the odometry-computed CELL bearing. */
    public void sample(long now, double turret, double bearing) {
        if (!Double.isFinite(turret) || !Double.isFinite(bearing)) return;
        history.addLast(new Sample(now, turret, bearing));
        while (!history.isEmpty() && (now - history.peekFirst().time > 1000 || history.size() > 200)) {
            history.removeFirst();
        }
    }
    /** Only fresh frames from the selected pipeline should be reported here. */
    public void reportDetection(long now, double frame, boolean detected) {
        if (!Double.isFinite(frame) || frame == lastSceneFrame) return;
        lastSceneFrame = frame;
        if (detected || now < noTagFramesAfter) {
            missingSince = Long.MIN_VALUE;
            missingFrames = 0;
        } else {
            if (lastSceneTime == Long.MIN_VALUE || now - lastSceneTime > 250
                    || missingSince == Long.MIN_VALUE) {
                missingSince = now;
                missingFrames = 0;
            }
            missingFrames++;
        }
        lastSceneTime = now;
        if (noTagConfirmed(now)) correctionTime = Long.MIN_VALUE;
    }
    public boolean noTagConfirmed(long now) {
        return missingSince != Long.MIN_VALUE && missingFrames >= 3
                && now >= missingSince && now - missingSince >= LOSS_CONFIRM_MS
                && now >= lastSceneTime && now - lastSceneTime <= MAX_AGE_MS;
    }
    /** Team verified: target camera-right gives negative tx; turret angles are positive left. */
    public boolean observe(long now, long captureTime, double frame, double tx) {
        if (!Double.isFinite(frame) || !Double.isFinite(tx) || Math.abs(tx) > 60 || frame == lastFrame
                || captureTime < captureAfter || now < captureTime
                || now - captureTime > MAX_AGE_MS || history.isEmpty()) return false;
        lastFrame = frame;
        Sample before = null, after = null;
        for (Sample item : history) {
            if (item.time <= captureTime) before = item;
            if (item.time >= captureTime) { after = item; break; }
        }
        if (before == null || after == null || after.time - before.time > 100) return false;
        double fraction = after.time == before.time ? 0
                : (double) (captureTime - before.time) / (after.time - before.time);
        double turret = before.turret + fraction * (after.turret - before.turret);
        double bearing = before.bearing + fraction * wrap(after.bearing - before.bearing);
        fieldBearing = wrap(turret + tx + bearing);
        correctionTime = captureTime;
        return true;
    }
    public boolean active(long now) {
        return correctionTime != Long.MIN_VALUE && now >= correctionTime && now - correctionTime <= MAX_AGE_MS;
    }
    public double bearing(long now, double chassisHeading) {
        return active(now) ? wrap(fieldBearing - chassisHeading) : Double.NaN;
    }
    private static double wrap(double degrees) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(degrees)), Math.cos(Math.toRadians(degrees))));
    }
}
