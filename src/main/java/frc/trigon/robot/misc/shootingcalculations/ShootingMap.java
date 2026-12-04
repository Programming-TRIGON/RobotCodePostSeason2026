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
    //    addPoint(HUB_MAP, 1.01, 6.4, Rotation2d.fromDegrees(20), 1);
        addPoint(HUB_MAP, 1.95, 6.6, Rotation2d.fromDegrees(20), 1, 1.05);
        addPoint(HUB_MAP, 2.31, 7.1, Rotation2d.fromDegrees(20), 1.12, 1.05);
        addPoint(HUB_MAP, 1.86 + 0.89, 7.7, Rotation2d.fromDegrees(20.5), 1.14, 1.05);
        //addPoint(HUB_MAP, 2.84, 7.7, Rotation2d.fromDegrees(20), 1, 1.05); finish this one
        addPoint(HUB_MAP, 3.53, 8.38, Rotation2d.fromDegrees(21), 1.30, 1.165);
        addPoint(HUB_MAP, 4.41, 8.85, Rotation2d.fromDegrees(24), 1.5, 1.35);

//        addPoint(HUB_MAP,2.2042, 7.2,Rotation2d.fromDegrees(20.1),1.17);
//        addPoint(HUB_MAP,2.7842, 7.9,Rotation2d.fromDegrees(20.5),1.17);

//        addPoint(HUB_MAP,4.9442, 9.4,Rotation2d.fromDegrees(35),1.18);

    }
    //  distance from ball exit point to bumper 0.30 meters
    //  distance from starting of the hub to the middle 0.59
    //  0.89 meter total plus

    private static void addDeliveryPoints() {
        addPoint(DELIVERY_MAP, 1.00, 2.71, Rotation2d.fromDegrees(37.0), 0.62);
        addPoint(DELIVERY_MAP, 2.00, 4.20, Rotation2d.fromDegrees(37.0), 0.82);
        addPoint(DELIVERY_MAP, 3.00, 5.40, Rotation2d.fromDegrees(37.0), 0.98);
        addPoint(DELIVERY_MAP, 4.50, 6.97, Rotation2d.fromDegrees(37.0), 1.20);
        addPoint(DELIVERY_MAP, 6.00, 8.40, Rotation2d.fromDegrees(37.0), 1.39);
        addPoint(DELIVERY_MAP, 7.50, 9.78, Rotation2d.fromDegrees(37.0), 1.56);
        addPoint(DELIVERY_MAP, 9.00, 11.16, Rotation2d.fromDegrees(37.0), 1.73);
        addPoint(DELIVERY_MAP, 11.00, 13.02, Rotation2d.fromDegrees(37.0), 1.93);
        addPoint(DELIVERY_MAP, 14.00, 15.99, Rotation2d.fromDegrees(37.0), 2.23);
        addPoint(DELIVERY_MAP, 18.00, 20.46, Rotation2d.fromDegrees(37.0), 2.61);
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