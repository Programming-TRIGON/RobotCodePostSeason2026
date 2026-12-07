package frc.trigon.robot.misc.shootingcalculations;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import frc.trigon.robot.subsystems.shooter.ShooterConstants;

public class ShootingMap {
    private static final InterpolatingTreeMap<Double, ShotParameters> HUB_MAP = new InterpolatingTreeMap<>(
            (Double start, Double end, Double q) -> (q - start) / (end - start),
            ShotParameters::interpolate
    );

    private static final InterpolatingTreeMap<Double, ShotParameters> DELIVERY_MAP = new InterpolatingTreeMap<>(
            (Double start, Double end, Double q) -> (q - start) / (end - start),
            ShotParameters::interpolate
    );

    /**
     * Boost multipliers are kept in their own maps so points can be added without a boost.
     * The boost is interpolated only between points that have one, and is clamped to the closest boost point outside that range.
     * If a map has no boost points, {@link ShooterConstants#DEFAULT_BOOST_MULTIPLIER} is used.
     */
    private static final InterpolatingDoubleTreeMap
            HUB_BOOST_MAP = new InterpolatingDoubleTreeMap(),
            DELIVERY_BOOST_MAP = new InterpolatingDoubleTreeMap();

    static {
        addHubPoints();
        addDeliveryPoints();
    }

    private static void addHubPoints() {
//    //    addPoint(HUB_MAP, 1.01, 6.4, Rotation2d.fromDegrees(20), 1);
//        addPoint(HUB_MAP, 1.95, 6.6, Rotation2d.fromDegrees(20), 1, 1.05);
////        addPoint(HUB_MAP,2.2042, 7.2,Rotation2d.fromDegrees(20.1),1.17);
//        addPoint(HUB_MAP, 2.31, 7.1, Rotation2d.fromDegrees(20), 1.12, 1.05);
//        addPoint(HUB_MAP, 2.75, 7.7, Rotation2d.fromDegrees(20.5), 1.14, 1.05);
//        addPoint(HUB_MAP, 3.53, 7.9, Rotation2d.fromDegrees(28), 1.21, 1.16);
//        addPoint(HUB_MAP, 4.12, 8.5, Rotation2d.fromDegrees(34), 1.28, 1.18);
//        addPoint(HUB_MAP, 4.79, 8.7, Rotation2d.fromDegrees(40), 1.13, 1.2);
////        addPoint(HUB_MAP,4.97, 8,Rotation2d.fromDegrees(20.5),1.17);
        // NO TOP ROLLERS – optimistic physics estimate, no boost headroom
        addPoint(HUB_MAP, 0.90, 10.2,  Rotation2d.fromDegrees(20), 0.53, 1.0);
        addPoint(HUB_MAP, 1.15, 10.25, Rotation2d.fromDegrees(20), 0.59, 1.0);
        addPoint(HUB_MAP, 1.40, 10.55, Rotation2d.fromDegrees(23), 0.64, 1.0);
        addPoint(HUB_MAP, 1.65, 10.85, Rotation2d.fromDegrees(26), 0.69, 1.0);
        addPoint(HUB_MAP, 1.90, 11.15, Rotation2d.fromDegrees(29), 0.73, 1.0);
        addPoint(HUB_MAP, 2.15, 11.5,  Rotation2d.fromDegrees(32), 0.75, 1.0);
        addPoint(HUB_MAP, 2.40, 11.8,  Rotation2d.fromDegrees(36), 0.76, 1.0);

    }
    //  distance from ball exit point to bumper 0.30 meters
    //  distance from starting of the hub to the middle 0.59
    //  0.89 meter total plus

    private static void addDeliveryPoints() {
//        addPoint(DELIVERY_MAP, 1.00, 3.85, Rotation2d.fromDegrees(20.0), 0.80, 1.1);
//        addPoint(DELIVERY_MAP, 1.75, 4.95, Rotation2d.fromDegrees(23.0), 0.97, 1.1);
//        addPoint(DELIVERY_MAP, 2.50, 5.74, Rotation2d.fromDegrees(26.0), 1.07, 1.1);
//        addPoint(DELIVERY_MAP, 3.25, 6.37, Rotation2d.fromDegrees(29.0), 1.14, 1.1);
//        addPoint(DELIVERY_MAP, 4.00, 6.92, Rotation2d.fromDegrees(32.0), 1.19, 1.1);
//        addPoint(DELIVERY_MAP, 4.75, 7.43, Rotation2d.fromDegrees(35.0), 1.23, 1.1);
//        addPoint(DELIVERY_MAP, 5.50, 7.91, Rotation2d.fromDegrees(38.0), 1.25, 1.1);
//        addPoint(DELIVERY_MAP, 6.25, 8.42, Rotation2d.fromDegrees(40.0), 1.29, 1.1);
//        addPoint(DELIVERY_MAP, 7.00, 8.99, Rotation2d.fromDegrees(40.0), 1.37, 1.1);
//        addPoint(DELIVERY_MAP, 7.61, 9.45, Rotation2d.fromDegrees(40.0), 1.43, 1.1);
//        addPoint(DELIVERY_MAP, 9.50, 9.45, Rotation2d.fromDegrees(40.0), 1.43, 1.1);
//        addPoint(DELIVERY_MAP, 11.50, 9.45, Rotation2d.fromDegrees(40.0), 1.43, 1.1);
//        addPoint(DELIVERY_MAP, 14.00, 9.45, Rotation2d.fromDegrees(40.0), 1.43, 1.1);
        // NO TOP ROLLERS – physics estimate, verify on field
        addPoint(DELIVERY_MAP, 1.00, 5.75, Rotation2d.fromDegrees(56), 0.55, 1.05);
        addPoint(DELIVERY_MAP, 1.50, 7.45, Rotation2d.fromDegrees(54), 0.66, 1.05);
        addPoint(DELIVERY_MAP, 2.00, 8.80, Rotation2d.fromDegrees(56), 0.73, 1.05);
        addPoint(DELIVERY_MAP, 2.50, 10.0, Rotation2d.fromDegrees(56), 0.81, 1.05);
    }

    /**
     * Adds a point without a boost. The boost at this distance will be interpolated from the points that do have one.
     */
    private static void addPoint(InterpolatingTreeMap<Double, ShotParameters> map, double distanceMeters, double velocityMetersPerSecond, Rotation2d pitch, double timeOfFlightSeconds) {
        map.put(distanceMeters, new ShotParameters(velocityMetersPerSecond, pitch, timeOfFlightSeconds));
    }

    /**
     * Adds a point with a calibrated boost multiplier (the multiplier applied to the shooter velocity at the start of shooting).
     */
    private static void addPoint(InterpolatingTreeMap<Double, ShotParameters> map, double distanceMeters, double velocityMetersPerSecond, Rotation2d pitch, double timeOfFlightSeconds, double boostMultiplier) {
        addPoint(map, distanceMeters, velocityMetersPerSecond, pitch, timeOfFlightSeconds);
        getBoostMap(map).put(distanceMeters, boostMultiplier);
    }

    private static InterpolatingDoubleTreeMap getBoostMap(InterpolatingTreeMap<Double, ShotParameters> map) {
        return map == DELIVERY_MAP ? DELIVERY_BOOST_MAP : HUB_BOOST_MAP;
    }

    public static ShotParameters getInterpolatedParameters(double distanceMeters, boolean isDelivery) {
        InterpolatingTreeMap<Double, ShotParameters> activeMap = isDelivery ? DELIVERY_MAP : HUB_MAP;

        if (activeMap.get(distanceMeters) == null)
            return new ShotParameters(0, new Rotation2d(), 0);
        return activeMap.get(distanceMeters);
    }

    public static double getInterpolatedBoostMultiplier(double distanceMeters, boolean isDelivery) {
        final Double boostMultiplier = (isDelivery ? DELIVERY_BOOST_MAP : HUB_BOOST_MAP).get(distanceMeters);
        return boostMultiplier == null ? ShooterConstants.DEFAULT_BOOST_MULTIPLIER : boostMultiplier;
    }
}