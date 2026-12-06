package frc.trigon.robot.poseestimation.robotposeestimator;

import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.trigon.lib.utilities.QuickSortHandler;
import frc.trigon.lib.utilities.flippable.Flippable;
import frc.trigon.robot.RobotContainer;
import frc.trigon.robot.constants.FieldConstants;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCamera;
import frc.trigon.robot.poseestimation.relativerobotposesource.RelativeRobotPoseSource;
import frc.trigon.robot.poseestimation.relativerobotposesource.RelativeRobotPoseSourceConstants;
import frc.trigon.robot.subsystems.swerve.SwerveConstants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;
import java.util.Map;

/**
 * A class that estimates the robot's pose using WPILib's {@link PoseEstimator} with {@link ArcLengthOdometry} as its odometry.
 */
public class RobotPoseEstimator implements AutoCloseable {
    private final PoseEstimator<SwerveModulePosition[]> poseEstimator = createPoseEstimator();
    private final ArcLengthOdometry arcLengthOdometry = createArcLengthOdometry();
    private final Field2d field = new Field2d();
    private final AprilTagCamera[] aprilTagCameras;
    private final RelativeRobotPoseSource relativeRobotPoseSource;
    private final boolean shouldUseRelativeRobotPoseSource;
    private boolean hasUpdateFromCameras = false;

    /**
     * Constructs a new RobotPoseEstimator and sets the relativeRobotPoseSource.
     * This constructor enables usage of a relative robot pose source and disables the use of april tags for pose estimation, and instead uses them to reset the relative robot pose source's offset.
     *
     * @param relativeRobotPoseSource the relative robot pose source that should be used to update the pose estimator
     * @param aprilTagCameras         the apriltag cameras that should be used to update the relative robot pose source
     */
    public RobotPoseEstimator(RelativeRobotPoseSource relativeRobotPoseSource, AprilTagCamera... aprilTagCameras) {
        this.aprilTagCameras = aprilTagCameras;
        this.relativeRobotPoseSource = relativeRobotPoseSource;
        this.shouldUseRelativeRobotPoseSource = true;

        initializeFieldWidget();
    }

    /**
     * Constructs a new RobotPoseEstimator.
     * This constructor disables the use of a relative robot pose source and instead uses april tags cameras for pose estimation.
     *
     * @param aprilTagCameras the cameras that should be used to update the pose estimator
     */
    public RobotPoseEstimator(AprilTagCamera... aprilTagCameras) {
        this.aprilTagCameras = aprilTagCameras;
        this.relativeRobotPoseSource = null;
        this.shouldUseRelativeRobotPoseSource = false;

        initializeFieldWidget();
    }

    @Override
    public void close() {
        field.close();
    }

    public void periodic() {
        if (shouldUseRelativeRobotPoseSource)
            updateFromRelativeRobotPoseSource();
        else
            updateFromAprilTagCameras();

        field.setRobotPose(getEstimatedRobotPose());
    }

    public void resetHeading() {
        final Rotation2d resetRotation = Flippable.isRedAlliance() ? Rotation2d.k180deg : Rotation2d.kZero;
        poseEstimator.resetRotation(resetRotation);
        final Pose2d resetOdometryPose = new Pose2d(getEstimatedRobotPose().getTranslation(), resetRotation);
        arcLengthOdometry.resetPose(resetOdometryPose);
    }

    /**
     * Resets the pose estimator to the given pose, and the gyro to the given pose's heading.
     *
     * @param newPose the pose to reset to, relative to the blue alliance's driver station right corner
     */
    public void resetPose(Pose2d newPose) {
//        RobotContainer.SWERVE.setHeading(newPose.getRotation());

        poseEstimator.resetPose(newPose);
        arcLengthOdometry.resetPose(newPose);
        if (shouldUseRelativeRobotPoseSource)
            relativeRobotPoseSource.resetOffset(newPose);
    }

    public void resetOdometry() {
        final Pose2d estimatedRobotPose = getEstimatedRobotPose();
        arcLengthOdometry.resetPose(estimatedRobotPose);
    }

    /**
     * @return the estimated pose of the robot, relative to the blue alliance's driver station right corner
     */
    @AutoLogOutput(key = "Poses/Robot/PoseEstimator/EstimatedRobotPose")
    public Pose2d getEstimatedRobotPose() {
        return poseEstimator.getEstimatedPosition();
    }

    /**
     * @return the odometry's estimated pose of the robot (without vision), relative to the blue alliance's driver station right corner
     */
    @AutoLogOutput(key = "Poses/Robot/PoseEstimator/EstimatedOdometryPose")
    public Pose2d getEstimatedOdometryPose() {
        return arcLengthOdometry.getPoseMeters();
    }

    public boolean hasUpdateFromCameras() {
        return hasUpdateFromCameras;
    }

    /**
     * Updates the pose estimator with the given swerve wheel positions and gyro rotations.
     * This function accepts an array of swerve wheel positions and an array of gyro rotations because the odometry can be updated at a faster rate than the main loop (which is 50 hertz).
     * This means you could have a couple of odometry updates per main loop, and you would want to update the pose estimator with all of them.
     * The pose estimator updates its own arc length odometry, and the separate logging odometry is updated with the same samples.
     *
     * @param swerveWheelPositions the swerve wheel positions accumulated since the last update
     * @param gyroRotations        the gyro rotations accumulated since the last update
     */
    public void updatePoseEstimatorOdometry(SwerveModulePosition[][] swerveWheelPositions, Rotation2d[] gyroRotations, double[] timestamps) {
        for (int i = 0; i < swerveWheelPositions.length; i++) {
            poseEstimator.updateWithTime(timestamps[i], gyroRotations[i], swerveWheelPositions[i]);
            arcLengthOdometry.update(gyroRotations[i], swerveWheelPositions[i]);
        }
    }

    /**
     * Gets the estimated pose of the robot at the target timestamp.
     * Unlike {@link #getPredictedRobotPose} which predicts a future pose, this gets a stored pose from the estimator's buffer.
     *
     * @param timestamp the Rio's FPGA timestamp
     * @return the robot's estimated pose at the timestamp
     */
    public Pose2d samplePoseAtTimestamp(double timestamp) {
        return poseEstimator.sampleAt(timestamp).orElse(null);
    }

    /**
     * Predicts the robot's pose after the specified time.
     * Unlike {@link #samplePoseAtTimestamp(double)} which gets a previous pose from the buffer, this predicts the future pose of the robot.
     *
     * @param seconds the number of seconds into the future to predict the robot's pose for
     * @return the predicted pose
     */
    public Pose2d getPredictedRobotPose(double seconds) {
        final ChassisSpeeds robotVelocity = RobotContainer.SWERVE.getSelfRelativeChassisSpeeds();
        final Twist2d robotVelocityTwist = new Twist2d(
                robotVelocity.vxMetersPerSecond * seconds,
                robotVelocity.vyMetersPerSecond * seconds,
                robotVelocity.omegaRadiansPerSecond * seconds
        );
        return getEstimatedRobotPose().exp(robotVelocityTwist);
    }

    private void initializeFieldWidget() {
        putAprilTagsOnFieldWidget();
        SmartDashboard.putData("Field", field);
        logTargetPath();
    }

    private void putAprilTagsOnFieldWidget() {
        for (Map.Entry<Integer, Pose3d> entry : FieldConstants.TAG_ID_TO_POSE.entrySet()) {
            final Pose2d tagPose = entry.getValue().toPose2d();
            field.getObject("Tag " + entry.getKey()).setPose(tagPose);
        }
    }

    /**
     * Logs and updates the field widget with the target PathPlanner path as an array of Pose2ds.
     */
    private void logTargetPath() {
        PathPlannerLogging.setLogActivePathCallback((pathPoses) -> {
            field.getObject("path").setPoses(pathPoses);
            Logger.recordOutput("PathPlanner/Path", pathPoses.toArray(new Pose2d[0]));
        });
        PathPlannerLogging.setLogTargetPoseCallback((pose) -> {
            RobotContainer.SWERVE.setTargetPathPlannerPose(pose);
            Logger.recordOutput("PathPlanner/TargetPose", pose);
        });
    }

    private void updateFromRelativeRobotPoseSource() {
        for (AprilTagCamera aprilTagCamera : aprilTagCameras) {
            aprilTagCamera.update();

            if (aprilTagCamera.isWithinBestTagRangeForAccurateSolvePNPResult() && isUnderMaximumSpeedForOffsetResetting())
                relativeRobotPoseSource.resetOffset(aprilTagCamera.getEstimatedRobotPose());
        }

        relativeRobotPoseSource.update();

        if (relativeRobotPoseSource.hasNewResult()) {
            poseEstimator.addVisionMeasurement(
                    relativeRobotPoseSource.getEstimatedRobotPose(),
                    relativeRobotPoseSource.getLatestResultTimestampSeconds(),
                    RelativeRobotPoseSourceConstants.STANDARD_DEVIATIONS.toMatrix()
            );
        }
    }

    private void updateFromAprilTagCameras() {
        final AprilTagCamera[] newResultCameras = getCamerasWithResults();

        this.hasUpdateFromCameras = newResultCameras.length > 0;
        sortCamerasByLatestResultTimestamp(newResultCameras);

        if (DriverStation.isDisabled() && resetPoseFromMultiTagResult(newResultCameras))
            return;

        for (AprilTagCamera aprilTagCamera : newResultCameras) {
            poseEstimator.addVisionMeasurement(
                    aprilTagCamera.getEstimatedRobotPose(),
                    aprilTagCamera.getLatestResultTimestampSeconds(),
                    aprilTagCamera.getCurrentStandardDeviations().toMatrix()
            );
        }
    }

    /**
     * Resets the whole pose (including heading) from the camera that sees the most tags, if any camera has a multi-tag result.
     * This is only done while the robot is disabled, so the heading is correct after a deploy or a power cycle without pressing reset heading.
     * The heading from the gyro is otherwise trusted much more than the cameras, so the cameras could never correct a wrong heading on their own.
     *
     * @param camerasWithResults the cameras that have a valid result this loop
     * @return if the pose was reset
     */
    private boolean resetPoseFromMultiTagResult(AprilTagCamera[] camerasWithResults) {
        AprilTagCamera bestCamera = null;
        for (AprilTagCamera aprilTagCamera : camerasWithResults) {
            if (!aprilTagCamera.hasMultiTagResult())
                continue;
            if (bestCamera == null || aprilTagCamera.getNumberOfVisibleTags() > bestCamera.getNumberOfVisibleTags())
                bestCamera = aprilTagCamera;
        }

        if (bestCamera == null)
            return false;

        final Pose2d cameraRobotPose = bestCamera.getBestSolvePNPRobotPose();
        resetPose(cameraRobotPose);
        Logger.recordOutput("Poses/Robot/PoseEstimator/DisabledResetFromCamera", bestCamera.getName());
        return true;
    }

    /**
     * Checks if the current velocity of the slow enough to get an accurate enough result to reset the offset of the {@link RelativeRobotPoseSource}.
     *
     * @return if the robot is moving slow enough to calculate an accurate offset result.
     */
    private boolean isUnderMaximumSpeedForOffsetResetting() {
        final ChassisSpeeds chassisSpeeds = RobotContainer.SWERVE.getSelfRelativeChassisSpeeds();
        final double currentTranslationVelocityMetersPerSecond = Math.hypot(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond);
        final double currentThetaVelocityRadiansPerSecond = chassisSpeeds.omegaRadiansPerSecond;
        return currentTranslationVelocityMetersPerSecond <= RobotPoseEstimatorConstants.MAXIMUM_TRANSLATION_VELOCITY_FOR_RELATIVE_ROBOT_POSE_SOURCE_OFFSET_RESETTING_METERS_PER_SECOND &&
                currentThetaVelocityRadiansPerSecond <= RobotPoseEstimatorConstants.MAXIMUM_THETA_VELOCITY_FOR_RELATIVE_ROBOT_POSE_SOURCE_OFFSET_RESETTING_RADIANS_PER_SECOND;
    }

    private AprilTagCamera[] getCamerasWithResults() {
        final AprilTagCamera[] camerasWithNewResult = new AprilTagCamera[aprilTagCameras.length];
        int index = 0;

        for (AprilTagCamera aprilTagCamera : aprilTagCameras) {
            aprilTagCamera.update();
            if (aprilTagCamera.hasValidResult() && aprilTagCamera.getEstimatedRobotPose() != null) {
                camerasWithNewResult[index] = aprilTagCamera;
                index++;
            }
        }

        return Arrays.copyOf(camerasWithNewResult, index);
    }

    private void sortCamerasByLatestResultTimestamp(AprilTagCamera[] aprilTagCameras) {
        QuickSortHandler.sort(aprilTagCameras, AprilTagCamera::getLatestResultTimestampSeconds);
    }

    private ArcLengthOdometry createArcLengthOdometry() {
        return new ArcLengthOdometry(
                SwerveConstants.KINEMATICS,
                new Rotation2d(),
                createEmptySwerveModulePositions()
        );
    }

    private PoseEstimator<SwerveModulePosition[]> createPoseEstimator() {
        return new PoseEstimator<>(
                SwerveConstants.KINEMATICS,
                createArcLengthOdometry(),
                RobotPoseEstimatorConstants.ODOMETRY_STANDARD_DEVIATIONS.toMatrix(),
                VecBuilder.fill(0, 0, 0)
        );
    }

    private SwerveModulePosition[] createEmptySwerveModulePositions() {
        return new SwerveModulePosition[]{
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
        };
    }
}