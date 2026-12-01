package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.opencv.core.Point;

import java.util.List;

/*
 * ==========================================================================================
 *  SHOOTER AIM  -  shared by the TeleOp AND the autonomous (BioBuzzAutoBase)
 * ==========================================================================================
 *
 *  Both programs use THIS file for:
 *    - the flywheel PID controller and its gains
 *    - the distance -> flywheel speed table
 *    - measuring how far the AprilTag is
 *
 *  So when you tune a number here (for example, after testing shots in TeleOp), the
 *  autonomous gets the same fix automatically. Tune once, both programs shoot the same.
 *
 *  HOW TO FILL IN THE SPEED TABLE (do this in TeleOp):
 *    1. Press Y to switch to MANUAL.
 *    2. Park at a distance (telemetry shows "Tag Distance").
 *    3. D-pad up/down until shots go in consistently.
 *    4. Write down that distance and "Flywheel Max Speed" in the table below.
 *    5. Repeat at 4-7 distances, from closest to farthest.
 * ==========================================================================================
 */
public class ShooterAim {

    // ---------------- TUNE ME: DISTANCE -> SPEED TABLE ----------------
    // Distances in inches (closest first), speeds in ticks/second. Farther = faster.
    // Between two rows the speed is filled in proportionally.
    public static final double[] DIST_INCHES = {  24,   36,   48,   60,   72,   96,  120};
    public static final double[] FLY_SPEEDS  = {1400, 1550, 1700, 1850, 2000, 2250, 2450};

    public static final double MIN_SPEED = 0.0;
    public static final double MAX_SPEED = 2500.0;

    // ---------------- TUNE ME: FLYWHEEL PID GAINS ----------------
    // kF ~ 1 / (max ticks per second the flywheel can reach). 1/2800 = 0.000357
    public static final double FLY_KP = 0.012;
    public static final double FLY_KI = 0.01;
    public static final double FLY_KD = 0.0;
    public static final double FLY_KF = 1. / 1800.;

    // ---------------- TUNE ME: DISTANCE MEASURING ----------------
    // Backup method if the SDK doesn't know the tag's real size (ftcPose == null):
    // distance ~= PIXEL_DISTANCE_CONSTANT / (tag width in pixels).
    // Calibrate: robot 48 in from the tag, read "Tag Pixel Size", set this to 48 * that number.
    public static final double PIXEL_DISTANCE_CONSTANT = 48.0 * 60.0;

    // Smoothing for the distance reading (0..1). Lower = smoother but slower to react.
    public static final double DISTANCE_SMOOTHING = 0.3;

    // Ignore speed changes smaller than this so the flywheel doesn't jitter (ticks/second)
    public static final double CHANGE_DEADBAND = 50.0;

    // Round speeds to this step so the numbers stay readable
    public static final double SPEED_ROUNDING = 10.0;

    // Flywheel counts as "ready" when it's within this fraction of the target (0.05 = 5%)
    public static final double READY_TOLERANCE = 0.05;

    // Every CELL tag on the HIVE (BIOBUZZ manual 9.9): red 30-37, blue 38-45.
    public static final int[] ALL_CELL_TAGS =
            {30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45};

    // ==========================================================================================
    //  VELOCITY PID (with feedforward)
    // ==========================================================================================
    public static class VelocityPID {
        final double kP, kI, kD, kF;
        double integral = 0;     // Running total of error over time
        double lastError = 0;    // Error from the previous update (for the D term)
        boolean first = true;    // True until the first update after a reset

        public VelocityPID(double kP, double kI, double kD, double kF) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
        }

        /** The flywheel PID with the shared gains above. */
        public static VelocityPID flywheel() {
            return new VelocityPID(FLY_KP, FLY_KI, FLY_KD, FLY_KF);
        }

        // Clear stored values (call whenever the motor is stopped)
        public void reset() {
            integral = 0;
            lastError = 0;
            first = true;
        }

        // Returns motor power from -1 to 1
        public double update(double target, double measured, double dt) {
            // How far off we are from the speed we want
            double error = target - measured;

            // Integral with anti-windup (I term can't contribute more than 0.3 power)
            integral += error * dt;
            if (kI != 0) {
                double limit = 0.3 / Math.abs(kI);
                integral = Range.clip(integral, -limit, limit);
            }

            // Derivative (skip the very first update)
            double derivative = (first || dt <= 0) ? 0 : (error - lastError) / dt;
            first = false;
            lastError = error;

            // Feedforward gives a base power for the target speed;
            // P, I and D correct whatever error is left.
            double output = kF * target + kP * error + kI * integral + kD * derivative;
            return Range.clip(output, -1.0, 1.0);
        }
    }

    // ==========================================================================================
    //  SMALL STATIC HELPERS
    // ==========================================================================================

    /** Linear interpolation through the distance -> speed table. */
    public static double speedForDistance(double inches) {
        // Closer than the first entry: use the slowest speed
        if (inches <= DIST_INCHES[0]) return FLY_SPEEDS[0];

        // Farther than the last entry: use the fastest speed
        int last = DIST_INCHES.length - 1;
        if (inches >= DIST_INCHES[last]) return FLY_SPEEDS[last];

        // Find the two table rows the distance falls between
        for (int i = 0; i < last; i++) {
            if (inches <= DIST_INCHES[i + 1]) {
                // t = how far between the two rows we are (0 = row i, 1 = row i+1)
                double t = (inches - DIST_INCHES[i]) / (DIST_INCHES[i + 1] - DIST_INCHES[i]);
                return FLY_SPEEDS[i] + t * (FLY_SPEEDS[i + 1] - FLY_SPEEDS[i]);
            }
        }
        return FLY_SPEEDS[last];
    }

    /** Average side length of the tag in pixels (bigger = closer). */
    public static double tagPixelSize(AprilTagDetection d) {
        Point[] c = d.corners;
        if (c == null || c.length < 4) return 0;

        // Add up the length of all 4 sides, then average them
        double total = 0;
        for (int i = 0; i < 4; i++) {
            Point a = c[i];
            Point b = c[(i + 1) % 4];   // Next corner (wraps back to corner 0)
            total += Math.hypot(a.x - b.x, a.y - b.y);
        }
        return total / 4.0;
    }

    /** True if the flywheel is close enough to the target to shoot. */
    public static boolean atSpeed(double target, double actual) {
        if (target == 0) return false;
        return Math.abs(target - actual) <= Math.abs(target) * READY_TOLERANCE;
    }

    /** True if id is in the list. An empty (or null) list means any tag counts. */
    static boolean isWanted(int[] wanted, int id) {
        if (wanted == null || wanted.length == 0) return true;
        for (int w : wanted) if (w == id) return true;
        return false;
    }

    // ==========================================================================================
    //  DISTANCE TRACKER  (one per OpMode: new ShooterAim())
    // ==========================================================================================
    private double rawDistance = -1;        // latest single reading (-1 = none)
    private double smoothedDistance = -1;   // smoothed reading used for speed (-1 = none)
    private double pixelSize = 0;
    private int tagId = -1;
    private boolean tagVisible = false;
    private String source = "-";
    private long lastFrameNanos = -1;       // so the same camera frame isn't counted twice

    private String lastChange = "none yet";
    private final ElapsedTime sinceChange = new ElapsedTime();

    /** Forget the distance (for example after moving to the other side of the HIVE). */
    public void reset() {
        rawDistance = -1;
        smoothedDistance = -1;
        pixelSize = 0;
        tagId = -1;
        tagVisible = false;
        source = "-";
        lastFrameNanos = -1;
    }

    /**
     * Reads the newest detections and updates the distance.
     * wanted = tag IDs to use (empty = any). Returns true if a new reading was taken.
     */
    public boolean update(List<AprilTagDetection> detections, int[] wanted) {
        // Pick the biggest (closest/clearest) wanted tag
        AprilTagDetection best = null;
        double bestPx = 0;
        for (AprilTagDetection d : detections) {
            if (!isWanted(wanted, d.id)) continue;
            double px = tagPixelSize(d);
            if (px > bestPx) {
                best = d;
                bestPx = px;
            }
        }

        if (best == null) {
            tagVisible = false;
            return false;
        }
        tagVisible = true;
        tagId = best.id;
        pixelSize = bestPx;

        // Same frame as last time? Then nothing new to learn.
        if (best.frameAcquisitionNanoTime == lastFrameNanos) return false;
        lastFrameNanos = best.frameAcquisitionNanoTime;

        if (best.ftcPose != null) {
            // SDK knows the tag's real size: accurate distance in inches
            rawDistance = best.ftcPose.range;
            source = "ftcPose";
        } else {
            // Fallback: smaller tag on screen = farther away
            rawDistance = PIXEL_DISTANCE_CONSTANT / bestPx;
            source = "pixel size";
        }
        if (rawDistance <= 0) return false;

        // Smooth it so one noisy frame doesn't swing the speed
        smoothedDistance = (smoothedDistance < 0)
                ? rawDistance   // First reading: use it as-is
                : smoothedDistance + DISTANCE_SMOOTHING * (rawDistance - smoothedDistance);
        return true;
    }

    /**
     * Picks the flywheel speed for the current distance (plus any driver trim).
     * Returns the new speed if it's a big enough change, otherwise returns current.
     * Each real change is saved as a "from -> to" message for telemetry.
     */
    public double adjustSpeed(double current, double trim) {
        if (!hasDistance()) return current;

        double newSpeed = speedForDistance(smoothedDistance) + trim;
        newSpeed = Math.round(newSpeed / SPEED_ROUNDING) * SPEED_ROUNDING;
        newSpeed = Range.clip(newSpeed, MIN_SPEED, MAX_SPEED);

        if (Math.abs(newSpeed - current) < CHANGE_DEADBAND) return current;

        lastChange = String.format("%.0f -> %.0f tps (%s by %.0f) @ %.1f in",
                current, newSpeed,
                newSpeed > current ? "UP" : "DOWN",
                Math.abs(newSpeed - current),
                smoothedDistance);
        sinceChange.reset();
        return newSpeed;
    }

    // ---------------- Getters (for telemetry) ----------------
    public boolean hasDistance()         { return smoothedDistance > 0; }
    public boolean isTagVisible()        { return tagVisible; }
    public int getTagId()                { return tagId; }
    public double getRawDistance()       { return rawDistance; }
    public double getSmoothedDistance()  { return smoothedDistance; }
    public double getPixelSize()         { return pixelSize; }
    public String getSource()            { return source; }
    public String getLastChange()        { return lastChange; }
    public double secondsSinceChange()   { return sinceChange.seconds(); }
}