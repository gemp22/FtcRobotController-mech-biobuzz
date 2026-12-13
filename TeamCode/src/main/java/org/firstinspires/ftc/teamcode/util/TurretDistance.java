package org.firstinspires.ftc.teamcode.util;

/**
 * Distance from a point on a turret's perimeter to a fixed point inside the turret.
 *
 * <p>Coordinate system: origin at the turret's rotation centre, X right, Y up.
 * Angles: 0° = +Y (up), growing counter-clockwise (90° = left, 180° = down, 270° = right).
 * The perimeter point at angle θ is Q = (−R·sin θ, R·cos θ).
 * The fixed point is given in the same units as the radius.
 *
 * <pre>
 *   d    = sqrt(px² + py²)                       // offset of the point from the centre
 *   φ    = atan2(−px, py)                        // direction of the point (0° = up, CCW)
 *   dist = sqrt(R² + d² − 2·R·d·cos(θ − φ))      // law of cosines
 *   max  = R + d   (at θ = φ + 180°)
 *   min  = R − d   (at θ = φ)
 *   norm = dist / max                            // in [ (R−d)/(R+d), 1 ]
 * </pre>
 */
public final class TurretDistance {

    /** Turret radius. */
    public static final double RADIUS = 52.5;

    /** Fixed point, relative to the turret centre (same units as RADIUS). Must be inside the circle. */
    public static final double POINT_X = 0;
    public static final double POINT_Y = -16.94; // Do not ask me, but it should be negative Y so at 0 degrees the normalized is 1 as expected

    // Precomputed terms so each call is one cos + one sqrt.
    private static final double POINT_DIST = Math.hypot(POINT_X, POINT_Y);
    /** Direction of the fixed point, radians, measured from +Y counter-clockwise. */
    private static final double POINT_ANGLE = Math.atan2(-POINT_X, POINT_Y);
    private static final double SUM_SQ = RADIUS * RADIUS + POINT_DIST * POINT_DIST;
    private static final double TWO_RD = 2.0 * RADIUS * POINT_DIST;

    /** Farthest possible distance (perimeter point diametrically opposite the fixed point). */
    public static final double MAX_DISTANCE = RADIUS + POINT_DIST;

    /** Nearest possible distance. */
    public static final double MIN_DISTANCE = RADIUS - POINT_DIST;

    static {
        if (POINT_DIST >= RADIUS) {
            throw new IllegalStateException("Fixed point must be strictly inside the turret circle");
        }
    }

    private TurretDistance() {
    }

    /**
     * Absolute distance from the perimeter point at {@code angleDeg} to the fixed point.
     *
     * @param angleDeg perimeter angle in degrees, 0° = up (+Y), counter-clockwise (any value, wraps naturally)
     */
    public static double distance(double angleDeg) {
        double t = Math.toRadians(angleDeg) - POINT_ANGLE;
        return Math.sqrt(Math.max(0.0, SUM_SQ - TWO_RD * Math.cos(t)));
    }

    /**
     * Distance normalized so the farthest possible distance equals 1.
     *
     * @param angleDeg perimeter angle in degrees, 0° = up (+Y), counter-clockwise (any value, wraps naturally)
     * @return value in [MIN_DISTANCE / MAX_DISTANCE, 1]
     */
    public static double normalizedDistance(double angleDeg) {
        return distance(angleDeg) / MAX_DISTANCE;
    }

    public static void main(String[] args) {
        System.out.printf("R=%.2f  P=(%.2f, %.2f)  d=%.4f  φ=%.2f°%n",
                RADIUS, POINT_X, POINT_Y, POINT_DIST, (Math.toDegrees(POINT_ANGLE) + 360.0) % 360.0);
        System.out.printf("max=%.4f  min=%.4f  (min normalized=%.4f)%n%n",
                MAX_DISTANCE, MIN_DISTANCE, MIN_DISTANCE / MAX_DISTANCE);
        for (int a = 0; a < 360; a += 30) {
            System.out.printf("θ=%3d°  dist=%8.4f  norm=%.4f%n", a, distance(a), normalizedDistance(a));
        }
    }
}
