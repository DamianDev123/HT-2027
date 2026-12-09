package org.firstinspires.ftc.teamcode.helpers;

/**
 * Pure angle math for aiming the turret at a field target.
 * <p>
 * No hardware, no Robot singleton, no library types: every input is a parameter.
 * <p>
 * Conventions:
 * <ul>
 *   <li>Field coordinates: Pedro field, inches (0-144).</li>
 *   <li>Robot heading: Pedro, radians, CCW positive, 0 = +X of the field.</li>
 *   <li>Turret command: degrees, 0 = robot forward, POSITIVE = CLOCKWISE seen from above
 *       (same sign as the value returned by Turret, {@code return -angle;}).</li>
 * </ul>
 */
public final class AngleMath {

    /** Below this distance (inches) the direction to the target is undefined. */
    public static final double MIN_TARGET_DISTANCE_IN = 1e-3;

    /** PLACEHOLDER: measure the real turret travel limits on the robot. Degrees, CW+. */
    public static final double MIN_TURRET_DEG = -200.0;

    /** PLACEHOLDER: measure the real turret travel limits on the robot. Degrees, CW+. */
    public static final double MAX_TURRET_DEG = 200.0;

    private AngleMath() {
    }

    /**
     * Wraps any angle into (-180, 180] degrees.
     *
     * @param angleDeg angle in degrees
     * @return equivalent angle in (-180, 180] degrees; NaN if the input is NaN or infinite
     */
    public static double wrapDeg(double angleDeg) {
        if (Double.isNaN(angleDeg) || Double.isInfinite(angleDeg)) {
            return Double.NaN;
        }
        double r = ((angleDeg % 360.0) + 360.0) % 360.0;
        if (r > 180.0) {
            r -= 360.0;
        }
        return r;
    }

    /**
     * Field angle from one point to another.
     *
     * @param fromXIn   start x, inches
     * @param fromYIn   start y, inches
     * @param targetXIn target x, inches
     * @param targetYIn target y, inches
     * @return angle in radians, CCW positive, 0 = +X of the field, in [-PI, PI]
     */
    public static double fieldAngleToTargetRad(double fromXIn, double fromYIn,
                                               double targetXIn, double targetYIn) {
        return Math.atan2(targetYIn - fromYIn, targetXIn - fromXIn);
    }

    /**
     * Angle to the target relative to the robot's forward direction.
     *
     * @param xIn            turret/robot x, inches
     * @param yIn            turret/robot y, inches
     * @param headingRad     robot heading, radians, CCW positive
     * @param targetXIn      target x, inches
     * @param targetYIn      target y, inches
     * @param fallbackCcwDeg value returned when the target is closer than
     *                       {@link #MIN_TARGET_DISTANCE_IN}, degrees CCW+
     * @return degrees, CCW positive (left), in (-180, 180]
     */
    public static double robotRelativeAngleToTargetDeg(double xIn, double yIn, double headingRad,
                                                       double targetXIn, double targetYIn,
                                                       double fallbackCcwDeg) {
        double dxIn = targetXIn - xIn;
        double dyIn = targetYIn - yIn;
        double distanceIn = Math.hypot(dxIn, dyIn);
        if (distanceIn < MIN_TARGET_DISTANCE_IN) {
            return fallbackCcwDeg;
        }
        double fieldAngleRad = Math.atan2(dyIn, dxIn);
        return wrapDeg(Math.toDegrees(fieldAngleRad - headingRad));
    }

    /**
     * Checks whether some equivalent angle {@code targetDeg + 360k} lies inside [minDeg, maxDeg].
     *
     * @param targetDeg angle, degrees
     * @param minDeg    lower limit, degrees (inclusive)
     * @param maxDeg    upper limit, degrees (inclusive)
     * @return true if reachable
     */
    public static boolean isReachable(double targetDeg, double minDeg, double maxDeg) {
        double kMin = Math.ceil((minDeg - targetDeg) / 360.0);
        double kMax = Math.floor((maxDeg - targetDeg) / 360.0);
        return kMin <= kMax;
    }

    /**
     * Among the equivalent angles {@code targetDeg + 360k} inside [minDeg, maxDeg], returns the
     * one closest to currentDeg. If none is inside, returns whichever limit (minDeg or maxDeg)
     * is angularly closer to targetDeg.
     *
     * @param targetDeg  desired angle, degrees (any range)
     * @param currentDeg current angle, degrees
     * @param minDeg     lower limit, degrees (inclusive)
     * @param maxDeg     upper limit, degrees (inclusive)
     * @return angle in [minDeg, maxDeg], degrees
     */
    public static double closestReachableDeg(double targetDeg, double currentDeg,
                                             double minDeg, double maxDeg) {
        double kMin = Math.ceil((minDeg - targetDeg) / 360.0);
        double kMax = Math.floor((maxDeg - targetDeg) / 360.0);

        if (kMin > kMax) {
            double toMinDeg = Math.abs(wrapDeg(targetDeg - minDeg));
            double toMaxDeg = Math.abs(wrapDeg(targetDeg - maxDeg));
            return (toMinDeg <= toMaxDeg) ? minDeg : maxDeg;
        }

        // |targetDeg + 360k - currentDeg| is convex in k, so the best k is the floor or ceil
        // of the real-valued optimum, clamped to [kMin, kMax]. No loop needed.
        double kIdeal = (currentDeg - targetDeg) / 360.0;
        double kLow = Math.max(kMin, Math.min(kMax, Math.floor(kIdeal)));
        double kHigh = Math.max(kMin, Math.min(kMax, Math.ceil(kIdeal)));

        double candLowDeg = targetDeg + 360.0 * kLow;
        double candHighDeg = targetDeg + 360.0 * kHigh;

        return (Math.abs(candLowDeg - currentDeg) <= Math.abs(candHighDeg - currentDeg))
                ? candLowDeg
                : candHighDeg;
    }

    /**
     * Turret command to aim at the goal, in turret command convention
     * (degrees, CW positive, 0 = robot forward), inside [minDeg, maxDeg], choosing the
     * shortest move from currentTurretDeg. If the turret is on the goal, keeps currentTurretDeg
     * (as far as the limits allow).
     *
     * @param xIn              turret x, inches (already the turret position, no offset added)
     * @param yIn              turret y, inches
     * @param headingRad       robot heading, radians, CCW positive
     * @param goalXIn          goal x, inches
     * @param goalYIn          goal y, inches
     * @param currentTurretDeg current turret angle, degrees, CW positive
     * @param minDeg           lower turret limit, degrees
     * @param maxDeg           upper turret limit, degrees
     * @return turret target, degrees, CW positive
     */
    public static double turretTargetDeg(double xIn, double yIn, double headingRad,
                                         double goalXIn, double goalYIn,
                                         double currentTurretDeg, double minDeg, double maxDeg) {
        double ccwDeg = robotRelativeAngleToTargetDeg(
                xIn, yIn, headingRad, goalXIn, goalYIn, -currentTurretDeg);
        double cmdDeg = -ccwDeg;
        return closestReachableDeg(cmdDeg, currentTurretDeg, minDeg, maxDeg);
    }

    /**
     * Same as {@link #turretTargetDeg(double, double, double, double, double, double, double, double)}
     * using {@link #MIN_TURRET_DEG} / {@link #MAX_TURRET_DEG}.
     *
     * @return turret target, degrees, CW positive
     */
    public static double turretTargetDeg(double xIn, double yIn, double headingRad,
                                         double goalXIn, double goalYIn,
                                         double currentTurretDeg) {
        return turretTargetDeg(xIn, yIn, headingRad, goalXIn, goalYIn,
                currentTurretDeg, MIN_TURRET_DEG, MAX_TURRET_DEG);
    }

    /**
     * Same as {@link #turretTargetDeg(double, double, double, double, double, double)},
     * but the current turret angle and the result are in radians (CW positive, 0 = robot forward).
     * Limits are still {@link #MIN_TURRET_DEG} / {@link #MAX_TURRET_DEG}.
     *
     * @param currentTurretRad current turret angle, radians, CW positive
     * @return turret target, radians, CW positive
     */
    public static double turretTargetRad(double xIn, double yIn, double headingRad,
                                         double goalXIn, double goalYIn,
                                         double currentTurretRad) {
        return Math.toRadians(turretTargetDeg(xIn, yIn, headingRad, goalXIn, goalYIn,
                Math.toDegrees(currentTurretRad)));
    }
}
