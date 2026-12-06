package frc.trigon.robot.commands.commandfactories.autonomous;

import com.pathplanner.lib.path.*;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.*;
import frc.trigon.lib.utilities.flippable.Flippable;
import frc.trigon.robot.RobotContainer;
import frc.trigon.robot.commands.commandfactories.ShootingCommands;
import frc.trigon.robot.constants.AutonomousConstants;
import frc.trigon.robot.constants.FieldConstants;
import frc.trigon.robot.subsystems.intake.IntakeCommands;
import frc.trigon.robot.subsystems.intake.IntakeConstants;
import frc.trigon.robot.subsystems.swerve.SwerveCommands;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;
import java.util.List;
import java.util.Objects;

public class GeneralAutonomousCommands {
    public static Command getAutonomousScoreCommand() {
        return new ConditionalCommand(
                getScoringCommand(AutonomousConstants.SHORT_SCORING_TIMEOUT_SECONDS).andThen(new InstantCommand(GeneralAutonomousCommands::setIsScoreFirstAutoToFalse)),
                getScoringCommand(AutonomousConstants.NORMAL_SCORING_TIMEOUT_SECONDS),
                () -> AutonomousConstants.IS_SCORE_FIRST_AUTO
        );
    }

    private static Command getScoringCommand(double timeout) {
        return new ConditionalCommand(
                getScoringInsideAllianceZoneCommand(timeout),
                new SequentialCommandGroup(
                        SwerveCommands.getFollowPathCommand(GeneralAutonomousCommands::getScoringOutsideAllianceZonePath),
                        getAutonomousShootAtHubCommand().withTimeout(timeout)
                ),

                FieldConstants::isRobotInAllianceZone
        );
    }

    public static Command getAutonomousDeliveryCommand() {
        return ShootingCommands.getShootingCommand().withTimeout(AutonomousConstants.DELIVERY_TIMEOUT);
    }

    public static Command getAutonomousCollectFromNeutralZoneCommand() {
        return new ConditionalCommand(
                getCollectCommand(
                        getGoToFirstIntakePathCommand(),
                        getFirstIntakePathCommand(),
                        AutonomousGenerator.shouldDoFastIntake.get() ? AutonomousConstants.FAST_FIRST_INTAKE_TIMEOUT : AutonomousConstants.FIRST_INTAKE_TIMEOUT
                ).andThen(new InstantCommand(GeneralAutonomousCommands::setIsIntakeFirstAutoToFalse)),

                getCollectCommand(
                        getGoToSecondIntakePathCommand(),
                        getSecondIntakePathCommand(),
                        AutonomousGenerator.shouldDoFastIntake.get() ? AutonomousConstants.FAST_SECOND_INTAKE_TIMEOUT : AutonomousConstants.SECOND_INTAKE_TIMEOUT
                ),

                () -> AutonomousConstants.IS_INTAKE_FIRST_AUTO
        );
    }

    private static Command getCollectCommand(Command goToCommand, Command intakePathCommand, double timeout) {
        return new SequentialCommandGroup(
                goToCommand,
                new ParallelCommandGroup(
                        intakePathCommand,
                        IntakeCommands.getSetTargetStateCommand(IntakeConstants.IntakeState.POWERED_OPEN)
                ).withTimeout(timeout)
        );
    }

    private static PathPlannerPath generatePathToPose(Pose2d endWayPoint, PathConstraints pathConstraints, double endPathVelocity, double endHeading, List<RotationTarget> rotationTargets, Pose2d... waypoints) {
        waypoints = Arrays.stream(waypoints).filter(Objects::nonNull).toArray(Pose2d[]::new);

        Pose2d[] waypointList = new Pose2d[waypoints.length + 2];

        Pose2d firstTarget = waypoints.length > 0 ? waypoints[0] : endWayPoint;

        double headingAngle = getHeadingAngle(firstTarget);

        waypointList[0] = new Pose2d(
                RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getX(),
                RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getY(),
                Rotation2d.fromRadians(headingAngle)
        );

        waypointList[waypointList.length - 1] = new Pose2d(
                endWayPoint.getX(),
                endWayPoint.getY(),
                Rotation2d.fromDegrees(endHeading)
        );

        for (int i = 0; i < waypoints.length; i++) {
            waypointList[i + 1] = waypoints[i];
        }

        PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(waypointList),
                rotationTargets,
                List.of(),
                List.of(),
                List.of(),
                pathConstraints,
                null,
                new GoalEndState(endPathVelocity, endWayPoint.getRotation()),
                false
        );

        path.preventFlipping = true;

        Logger.recordOutput("Autonomous/currentGoToPath", path.getPathPoses().toArray(new Pose2d[0]));

        return path;
    }

    private static PathPlannerPath getScoringOutsideAllianceZonePath() {
        boolean isRight = FieldConstants.isRight();

        Pose2d scoringPose = isRight
                ? AutonomousConstants.LEFT_SCORING_POSE
                : AutonomousConstants.RIGHT_SCORING_POSE,

                trenchExit = isRight
                        ? AutonomousConstants.RIGHT_TRENCH_EXIT_POSE
                        : AutonomousConstants.LEFT_TRENCH_EXIT_POSE,

                trenchEntrance = isRight
                        ? AutonomousConstants.RIGHT_TRENCH_ENTRANCE_POSE
                        : AutonomousConstants.LEFT_TRENCH_ENTRANCE_POSE,

                firstWaypoint = new Pose2d(trenchExit.getTranslation(), Rotation2d.fromDegrees(0)),
                secondWaypoint = new Pose2d(trenchEntrance.getTranslation(), Rotation2d.fromDegrees(0));

        boolean isBetweenWaypoints = isRobotBetweenWaypoints(firstWaypoint, secondWaypoint);

        if (isBetweenWaypoints) {
            firstWaypoint = null;
        }

        List<RotationTarget> rotationTargets = getScoringRotationTargets(isBetweenWaypoints);

        Rotation2d finalScoringRotation = Rotation2d.fromDegrees(
                AutonomousGenerator.shouldDoFastIntake.get() ? 0 : 180
        );

        scoringPose = new Pose2d(scoringPose.getTranslation(), finalScoringRotation);

        PathPlannerPath path = generatePathToPose(
                scoringPose,
                AutonomousConstants.SCORING_CONSTRAINTS,
                AutonomousConstants.END_PATH_VELOCITY,
                0,
                rotationTargets,
                firstWaypoint,
                secondWaypoint
        );

        Logger.recordOutput("Autonomous/scorePath", path.getPathPoses().toArray(new Pose2d[0]));

        return path;
    }

    private static Command getScoringInsideAllianceZoneCommand(double timeout) {
        return new ConditionalCommand(
                new SequentialCommandGroup(
                        SwerveCommands.getFollowPathCommand(GeneralAutonomousCommands::getFixedScoringPath),
                        getAutonomousShootAtHubCommand().withTimeout(timeout)
                ),

                getAutonomousShootAtHubCommand().withTimeout(timeout),

                GeneralAutonomousCommands::isRobotAboutToHitWallWhileScoring
        );
    }

    private static PathPlannerPath getFixedScoringPath() {
        Pose2d endPose = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getY() >= 7.15
                ? getNewRobotPoseForRightScoring()
                : getNewRobotPoseForLeftScoring();

        double endHeading = Math.toDegrees(getHeadingAngle(endPose));

        PathPlannerPath path = generatePathToPose(
                endPose,
                AutonomousConstants.SLOW_PATH_CONSTRAINTS,
                AutonomousConstants.END_PATH_VELOCITY,
                endHeading,
                AutonomousConstants.FIXED_SCORING_ROTATION_TARGET
        );

        Logger.recordOutput("Autonomous/goToFixedScoringPath", path.getPathPoses().toArray(new Pose2d[0]));

        return path;
    }

    private static boolean isRobotAboutToHitWallWhileScoring() {
        double robotY = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getY();

        boolean isAboutToHitWall = robotY >= 7.15 || robotY <= 0.85;

        Logger.recordOutput("Autonomous/isRobotAboutToHitWallWhileScoring", isAboutToHitWall);

        return isAboutToHitWall;
    }

    private static Pose2d getNewRobotPoseForRightScoring() {
        Pose2d pose = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose();

        return new Pose2d(
                pose.getX(),
                pose.getY() - 1.5,
                pose.getRotation()
        );
    }

    private static Pose2d getNewRobotPoseForLeftScoring() {
        Pose2d pose = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose();

        return new Pose2d(
                pose.getX(),
                pose.getY() + 1.5,
                pose.getRotation()
        );
    }

    private static Command getGoToFirstIntakePathCommand() {
        return SwerveCommands.getFollowPathCommand(() -> {
            boolean isRight = FieldConstants.isRight();
            boolean shouldDoFastAutonomous = AutonomousGenerator.shouldDoFastIntake.get();

            Pose2d endWaypoint = isRight
                    ? AutonomousConstants.END_LEFT_POSE_FOR_GOTO_FIRST_INTAKE_POSE
                    : AutonomousConstants.END_RIGHT_POSE_FOR_GOTO_FIRST_INTAKE_POSE;

            double endHeading = isRight
                    ? AutonomousConstants.LEFT_FIRST_STARTING_HEADING_ANGLE
                    : AutonomousConstants.FIRST_STARTING_HEADING_ANGLE;

            Pose2d firstWaypoint = isRight
                    ? AutonomousConstants.RIGHT_TRENCH_ENTRANCE_POSE
                    : AutonomousConstants.LEFT_TRENCH_ENTRANCE_POSE;

            Pose2d secondWaypoint = isRight
                    ? AutonomousConstants.RIGHT_TRENCH_EXIT_POSE
                    : AutonomousConstants.LEFT_TRENCH_EXIT_POSE;

            Rotation2d trenchHeading = secondWaypoint.getTranslation()
                    .minus(firstWaypoint.getTranslation()).getAngle();

            firstWaypoint = new Pose2d(firstWaypoint.getTranslation(), trenchHeading);
            secondWaypoint = new Pose2d(secondWaypoint.getTranslation(), trenchHeading);

            Rotation2d robotRotation = Rotation2d.fromDegrees(
                    shouldDoFastAutonomous ? 180 : 0
            );

            Rotation2d finalRotation = endWaypoint.getRotation();

            Rotation2d intermediateRotation = robotRotation.interpolate(finalRotation, 0.5);

            List<RotationTarget> rotationTargets;

            if (isRobotBetweenWaypoints(firstWaypoint, secondWaypoint)) {
                firstWaypoint = null;

                Rotation2d currentRotation = RobotContainer.ROBOT_POSE_ESTIMATOR
                        .getEstimatedRobotPose().getRotation();

                rotationTargets = List.of(
                        new RotationTarget(1.0, currentRotation),
                        new RotationTarget(1.5, currentRotation.interpolate(finalRotation, 0.5)),
                        new RotationTarget(1.8, finalRotation)
                );

            } else if (FieldConstants.isRobotInAllianceZone()) {
                rotationTargets = List.of(
                        new RotationTarget(1.0, robotRotation),
                        new RotationTarget(2.0, robotRotation),
                        new RotationTarget(2.5, intermediateRotation),
                        new RotationTarget(2.8, finalRotation)
                );

            } else {
                firstWaypoint = null;
                secondWaypoint = null;

                rotationTargets = List.of(
                        new RotationTarget(0.8, finalRotation)
                );
            }

            PathPlannerPath path = generatePathToPose(
                    endWaypoint,
                    AutonomousConstants.GOTO_INTAKE_CONSTRAINTS,
                    AutonomousConstants.END_GOTO_PATH_VELOCITY,
                    endHeading,
                    rotationTargets,
                    firstWaypoint,
                    secondWaypoint
            );

            Logger.recordOutput("Autonomous/GoToFirstIntakePath", path.getPathPoses().toArray(new Pose2d[0]));

            return path;
        });
    }

    private static Command getGoToSecondIntakePathCommand() {
        return SwerveCommands.getFollowPathCommand(() -> {
            boolean isRight = FieldConstants.isRight();
            boolean shouldDoFastAutonomous = AutonomousGenerator.shouldDoFastIntake.get();

            Pose2d endWaypoint = isRight
                    ? AutonomousConstants.END_LEFT_POSE_FOR_GOTO_SECOND_INTAKE_POSE
                    : AutonomousConstants.END_RIGHT_POSE_FOR_GOTO_SECOND_INTAKE_POSE;

            double endHeading = isRight
                    ? AutonomousConstants.LEFT_SECOND_STARTING_HEADING_ANGLE
                    : AutonomousConstants.SECOND_STARTING_HEADING_ANGLE;

            Pose2d firstWaypoint = isRight
                    ? AutonomousConstants.RIGHT_TRENCH_ENTRANCE_POSE
                    : AutonomousConstants.LEFT_TRENCH_ENTRANCE_POSE;

            Pose2d secondWaypoint = isRight
                    ? AutonomousConstants.RIGHT_TRENCH_EXIT_POSE
                    : AutonomousConstants.LEFT_TRENCH_EXIT_POSE;

            Rotation2d trenchHeading = secondWaypoint.getTranslation()
                    .minus(firstWaypoint.getTranslation()).getAngle();

            firstWaypoint = new Pose2d(firstWaypoint.getTranslation(), trenchHeading);
            secondWaypoint = new Pose2d(secondWaypoint.getTranslation(), trenchHeading);

            Rotation2d robotRotation = Rotation2d.fromDegrees(
                    shouldDoFastAutonomous ? 180 : 0
            );

            Rotation2d finalRotation = endWaypoint.getRotation();

            Rotation2d intermediateRotation = robotRotation.interpolate(finalRotation, 0.5);

            List<RotationTarget> rotationTargets;

            if (isRobotBetweenWaypoints(firstWaypoint, secondWaypoint)) {
                firstWaypoint = null;

                Rotation2d currentRotation = RobotContainer.ROBOT_POSE_ESTIMATOR
                        .getEstimatedRobotPose().getRotation();

                rotationTargets = List.of(
                        new RotationTarget(1.0, currentRotation),
                        new RotationTarget(1.5, currentRotation.interpolate(finalRotation, 0.5)),
                        new RotationTarget(1.8, finalRotation)
                );

            } else if (FieldConstants.isRobotInAllianceZone()) {
                rotationTargets = List.of(
                        new RotationTarget(1.0, robotRotation),
                        new RotationTarget(2.0, robotRotation),
                        new RotationTarget(2.5, intermediateRotation),
                        new RotationTarget(2.8, finalRotation)
                );

            } else {
                firstWaypoint = null;
                secondWaypoint = null;

                rotationTargets = List.of(
                        new RotationTarget(0.8, finalRotation)
                );
            }

            PathPlannerPath path = generatePathToPose(
                    endWaypoint,
                    AutonomousConstants.GOTO_INTAKE_CONSTRAINTS,
                    AutonomousConstants.END_GOTO_PATH_VELOCITY,
                    endHeading,
                    rotationTargets,
                    firstWaypoint,
                    secondWaypoint
            );

            Logger.recordOutput("Autonomous/GoToSecondIntakePath", path.getPathPoses().toArray(new Pose2d[0]));

            return path;
        });
    }

    private static PathPlannerPath getFirstIntakePath() {
        boolean isRight = FieldConstants.isRight();
        boolean shouldDoFastAutonomous = AutonomousGenerator.shouldDoFastIntake.get();

        Pose2d endPose = getAlliancePose(isRight
                ? AutonomousConstants.FIRST_RIGHT_END_INTAKE_POSE
                : AutonomousConstants.FIRST_LEFT_END_INTAKE_POSE);

        Pose2d middlePose = getAlliancePose(isRight
                ? AutonomousConstants.FIRST_RIGHT_MIDDLE_POSE
                : AutonomousConstants.FIRST_LEFT_MIDDLE_POSE);

        Rotation2d currentRotation = RobotContainer.ROBOT_POSE_ESTIMATOR
                .getEstimatedRobotPose().getRotation();

        Rotation2d finalRotation = Rotation2d.fromDegrees(
                shouldDoFastAutonomous ? 0 : 180
        );

        endPose = new Pose2d(endPose.getTranslation(), finalRotation);

        List<RotationTarget> rotationTargets;

        if (shouldDoFastAutonomous) {
            Rotation2d middleRotation = Rotation2d.fromDegrees(
                    isRight ? 15 : -15
            );

            Rotation2d firstRotation = currentRotation.interpolate(middleRotation, 0.5);
            Rotation2d lastRotation = middleRotation.interpolate(finalRotation, 0.5);

            rotationTargets = List.of(
                    new RotationTarget(0.5, firstRotation),
                    new RotationTarget(1.0, middleRotation),
                    new RotationTarget(1.5, lastRotation)
            );

        } else {
            rotationTargets = isRight
                    ? AutonomousConstants.FIRST_RIGHT_INTAKE_ROTATION_TARGETS
                    : AutonomousConstants.FIRST_LEFT_INTAKE_ROTATION_TARGETS;
        }

        PathPlannerPath path = generatePathToPose(
                endPose,
                AutonomousConstants.INTAKE_CONSTRAINTS,
                AutonomousConstants.END_INTAKE_PATH_VELOCITY,
                Flippable.isRedAlliance() ? 0 : 180,
                rotationTargets,
                middlePose
        );

        path.preventFlipping = true;

        Logger.recordOutput("Autonomous/firstIntakePath", path.getPathPoses().toArray(new Pose2d[0]));

        return path;
    }

    private static PathPlannerPath getSecondIntakePath() {
        boolean isRight = FieldConstants.isRight();
        boolean shouldDoFastAutonomous = AutonomousGenerator.shouldDoFastIntake.get();

        Pose2d endPose = getAlliancePose(isRight
                ? AutonomousConstants.SECOND_RIGHT_END_INTAKE_POSE
                : AutonomousConstants.SECOND_LEFT_END_INTAKE_POSE);

        Pose2d middlePose = getAlliancePose(isRight
                ? AutonomousConstants.SECOND_RIGHT_MIDDLE_POSE
                : AutonomousConstants.SECOND_LEFT_MIDDLE_POSE);

        Rotation2d currentRotation = RobotContainer.ROBOT_POSE_ESTIMATOR
                .getEstimatedRobotPose().getRotation();

        Rotation2d finalRotation = Rotation2d.fromDegrees(
                shouldDoFastAutonomous ? 0 : 180
        );

        endPose = new Pose2d(endPose.getTranslation(), finalRotation);

        List<RotationTarget> rotationTargets;

        if (shouldDoFastAutonomous) {
            Rotation2d middleRotation = Rotation2d.fromDegrees(
                    isRight ? 46 : -46
            );

            Rotation2d firstRotation = currentRotation.interpolate(middleRotation, 0.5);
            Rotation2d lastRotation = middleRotation.interpolate(finalRotation, 0.5);

            rotationTargets = List.of(
                    new RotationTarget(0.5, firstRotation),
                    new RotationTarget(1.0, middleRotation),
                    new RotationTarget(1.5, lastRotation)
            );

        } else {
            rotationTargets = isRight
                    ? AutonomousConstants.SECOND_RIGHT_INTAKE_ROTATION_TARGETS
                    : AutonomousConstants.SECOND_LEFT_INTAKE_ROTATION_TARGETS;
        }

        PathPlannerPath path = generatePathToPose(
                endPose,
                AutonomousConstants.INTAKE_CONSTRAINTS,
                AutonomousConstants.END_INTAKE_PATH_VELOCITY,
                Flippable.isRedAlliance() ? 0 : 180,
                rotationTargets,
                middlePose
        );

        path.preventFlipping = true;

        Logger.recordOutput("Autonomous/secondIntakePath", path.getPathPoses().toArray(new Pose2d[0]));

        return path;
    }

    private static Command getFirstIntakePathCommand() {
        return SwerveCommands.getFollowPathCommand(GeneralAutonomousCommands::getFirstIntakePath);
    }

    private static Command getSecondIntakePathCommand() {
        return SwerveCommands.getFollowPathCommand(GeneralAutonomousCommands::getSecondIntakePath);
    }

    private static boolean isRobotBetweenWaypoints(Pose2d firstWaypoint, Pose2d secondWaypoint) {
        double robotX = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getX();

        return robotX >= Math.min(firstWaypoint.getX(), secondWaypoint.getX()) && robotX <= Math.max(firstWaypoint.getX(), secondWaypoint.getX());
    }

    private static Pose2d getAlliancePose(Pose2d pose) {
        return Flippable.isRedAlliance() ? FlippingUtil.flipFieldPose(pose) : pose;
    }

    private static void setIsIntakeFirstAutoToFalse() {
        AutonomousConstants.IS_INTAKE_FIRST_AUTO = false;
    }

    private static void setIsScoreFirstAutoToFalse() {
        AutonomousConstants.IS_SCORE_FIRST_AUTO = false;
    }

    private static double getHeadingAngle(Pose2d targetPose) {
        double headingAngle = Math.atan2(
                targetPose.getY() - RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getY(),
                targetPose.getX() - RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getX()
        );

        return headingAngle;
    }

    private static List<RotationTarget> getScoringRotationTargets(boolean isBetweenWaypoints) {
        Rotation2d rotation = Rotation2d.fromDegrees(
                AutonomousGenerator.shouldDoFastIntake.get() ? 0 : 180
        );

        return isBetweenWaypoints
                ? List.of(new RotationTarget(1.0, rotation))
                : List.of(
                new RotationTarget(1.0, rotation),
                new RotationTarget(2.0, rotation)
        );
    }

    private static Command getAutonomousShootAtHubCommand() {
        return new ParallelCommandGroup(
                ShootingCommands.getAutonomousShootingAtHubCommand(),
                new WaitCommand(3).andThen(IntakeCommands.getSetTargetStateCommand(IntakeConstants.IntakeState.CLOSE))
        );
    }
}