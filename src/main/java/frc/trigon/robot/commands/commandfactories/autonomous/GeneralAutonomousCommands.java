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

import edu.wpi.first.wpilibj2.command.Command;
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
                getScoringCommand(AutonomousConstants.SHORT_SCORING_TIMEOUT_SECONDS).andThen(new InstantCommand(GeneralAutonomousCommands::setScoreToFalse)),
                getScoringCommand(AutonomousConstants.NORMAL_SCORING_TIMEOUT_SECONDS),

                () -> AutonomousConstants.IS_SCORE_FIRST_AUTO
        );
    }

    private static Command getScoringCommand(double timeout) {
        return new ConditionalCommand(
                getScoringInsideAllianceZone(timeout),

                 new SequentialCommandGroup(
                     SwerveCommands.getFollowPathCommand(GeneralAutonomousCommands::scoreOutSideOfAllianceZone),
                     ShootingCommands.getAutonomousShootingAtHubCommand().withTimeout(timeout)
                 ),

                FieldConstants::isRobotInAllianceZone
        );
    }

    public static Command getAutonomousDeliveryCommand() {
        return ShootingCommands.getShootingCommand().withTimeout(AutonomousConstants.NORMAL_DELIVERY_TIMEOUT);
    }

    public static Command getAutonomousCollectFromNaturalZoneCommand() {
        return new ConditionalCommand(
                getCollectCommand(
                        getGoToFirstIntakePathCommand(),
                        getFirstIntakePathCommand()
                ).andThen(new InstantCommand(GeneralAutonomousCommands::setIntakeToFalse)),

                getCollectCommand(
                        getGoToSecondIntakePathCommand(),
                        getSecondIntakePathCommand()
                ),
                () -> AutonomousConstants.IS_INTAKE_FIRST_AUTO
        );
    }

    private static Command getCollectCommand(Command goToCommand, Command intakePathCommand) {
        return new SequentialCommandGroup(
                goToCommand.deadlineFor(IntakeCommands.getSetTargetStateCommand(IntakeConstants.IntakeState.POWERED_OPEN)),
                new ParallelCommandGroup(
                        intakePathCommand,
                        IntakeCommands.getSetTargetStateCommand(IntakeConstants.IntakeState.POWERED_OPEN)
                ).withTimeout(AutonomousConstants.NORMAL_INTAKE_TIMEOUT)
        );
    }

    private static PathPlannerPath goToPose(Pose2d endWayPoint, PathConstraints pathConstraints, double endPathVelocity, double endHeading, List<RotationTarget> rotationTargets, Pose2d... waypoints) {
        waypoints = Arrays.stream(waypoints).filter(Objects::nonNull).toArray(Pose2d[]::new);
        Pose2d[] waypointList = new Pose2d[waypoints.length + 2];

        Pose2d firstTarget = waypoints.length > 0 ? waypoints[0] : endWayPoint;

        double headingAngle = headingAngle(firstTarget);

        waypointList[0] = new Pose2d(RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getX(), RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getY(), Rotation2d.fromRadians(headingAngle));
        waypointList[waypointList.length - 1] = new Pose2d(endWayPoint.getX(), endWayPoint.getY(), Rotation2d.fromDegrees(endHeading));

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

    private static PathPlannerPath scoreOutSideOfAllianceZone() {
        boolean isRight = FieldConstants.isRight();

        Pose2d scoringPose = isRight ? AutonomousConstants.LEFT_SCORING_POSE : AutonomousConstants.RIGHT_SCORING_POSE,
                trenchExit = isRight ? AutonomousConstants.RIGHT_TRENCH_EXIT_POSE : AutonomousConstants.LEFT_TRENCH_EXIT_POSE,
                trenchEntrance = isRight ? AutonomousConstants.RIGHT_TRENCH_ENTRANCE_POSE : AutonomousConstants.LEFT_TRENCH_ENTRANCE_POSE,
                firstWaypoint =  new Pose2d(trenchExit.getTranslation(), Rotation2d.fromDegrees(0)),
                secondWaypoint = new Pose2d(trenchEntrance.getTranslation(), Rotation2d.fromDegrees(0));

        if (isRobotBetweenWaypoints(firstWaypoint, secondWaypoint)) {
            firstWaypoint = null;
        }

        List<RotationTarget> rotationTarget = FieldConstants.isRight() ? AutonomousConstants.RIGHT_SCORING_ROTATION_TARGETS : AutonomousConstants.LEFT_SCORING_ROTATION_TARGETS;

        PathPlannerPath path = goToPose(
                scoringPose,
                AutonomousConstants.SCORING_CONSTRAINTS,
                AutonomousConstants.END_PATH_VELOCITY,
                0,
                rotationTarget,
                firstWaypoint,
                secondWaypoint
        );

        Logger.recordOutput("Autonomous/scorePath", path.getPathPoses().toArray(new Pose2d[0]));

        return path;
    }

    private static Command getScoringInsideAllianceZone(double timeout) {
        Pose2d endPose = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getY() >= 7.15
                ? getNewRobotPoseForRightScoring()
                : getNewRobotPoseForLeftScoring();

        double endHeading = Math.toDegrees(headingAngle(endPose));

        PathPlannerPath path = goToPose(
                endPose,
                AutonomousConstants.SLOW_PATH_CONSTRAINTS,
                AutonomousConstants.END_PATH_VELOCITY,
                endHeading,
                AutonomousConstants.FIXED_SCORING_ROTATION_TARGET
        );

        Logger.recordOutput("Autonomous/goToFixedScoringPath", path.getPathPoses().toArray(new Pose2d[0]));

        return new ConditionalCommand(
                new SequentialCommandGroup(
                        SwerveCommands.getFollowPathCommand(() -> path),
                        ShootingCommands.getAutonomousShootingAtHubCommand().withTimeout(timeout)
                ),
                ShootingCommands.getAutonomousShootingAtHubCommand().withTimeout(timeout),
                GeneralAutonomousCommands::isRobotAboutToHitWallWhileScoring
        );
    }

    private static boolean isRobotAboutToHitWallWhileScoring() {
        double robotY = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getY();

        boolean isAboutToHitWall = robotY >= 7.15 || robotY <= 0.85;

        Logger.recordOutput("Autonomous/isRobotAboutToHitWallWhileScoring", isAboutToHitWall);

        return isAboutToHitWall;
    }

    private static Pose2d getNewRobotPoseForRightScoring() {
        Pose2d pose = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose();

        return new Pose2d(pose.getX(), pose.getY() - 1.5, pose.getRotation());
    }

    private static Pose2d getNewRobotPoseForLeftScoring() {
        Pose2d pose = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose();

        return new Pose2d(pose.getX(), pose.getY() + 1.5, pose.getRotation());
    }

    private static Command getGoToFirstIntakePathCommand() {
        return SwerveCommands.getFollowPathCommand(() -> {
            boolean isRight = FieldConstants.isRight();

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

            List<RotationTarget> rotationTargets;

            if (isRobotBetweenWaypoints(firstWaypoint, secondWaypoint)) {
                firstWaypoint = null;

                Rotation2d currentRotation = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getRotation();

                rotationTargets = List.of(
                        new RotationTarget(0.0, currentRotation),
                        new RotationTarget(1.0, currentRotation)
                );
            } else if (FieldConstants.isRobotInAllianceZone()) {
                rotationTargets = List.of(
                        new RotationTarget(1.0, Rotation2d.fromDegrees(0)),
                        new RotationTarget(2.0, Rotation2d.fromDegrees(0))
                );
            } else {
                firstWaypoint = null;
                secondWaypoint = null;
                rotationTargets = List.of();
            }

            return goToPose(
                    endWaypoint,
                    AutonomousConstants.GOTO_INTAKE_CONSTRAINTS,
                    AutonomousConstants.END_GOTO_PATH_VELOCITY,
                    endHeading,
                    rotationTargets,
                    firstWaypoint,
                    secondWaypoint
            );
        });
    }

    private static Command getGoToSecondIntakePathCommand() {
        return SwerveCommands.getFollowPathCommand(() -> {
            boolean isRight = FieldConstants.isRight();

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

            Rotation2d trenchHeading = secondWaypoint.getTranslation().minus(firstWaypoint.getTranslation()).getAngle();

            firstWaypoint = new Pose2d(firstWaypoint.getTranslation(), trenchHeading);
            secondWaypoint = new Pose2d(secondWaypoint.getTranslation(), trenchHeading);

            List<RotationTarget> rotationTargets;

            if (isRobotBetweenWaypoints(firstWaypoint, secondWaypoint)) {
                firstWaypoint = null;

                Rotation2d currentRotation = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getRotation();

                rotationTargets = List.of(
                        new RotationTarget(0.0, currentRotation),
                        new RotationTarget(1.0, currentRotation)
                );
            } else if (FieldConstants.isRobotInAllianceZone()) {
                rotationTargets = List.of(
                        new RotationTarget(1.0, Rotation2d.fromDegrees(0)),
                        new RotationTarget(2.0, Rotation2d.fromDegrees(0))
                );
            } else {
                firstWaypoint = null;
                secondWaypoint = null;
                rotationTargets = List.of();
            }

            return goToPose(
                    endWaypoint,
                    AutonomousConstants.GOTO_INTAKE_CONSTRAINTS,
                    AutonomousConstants.END_GOTO_PATH_VELOCITY,
                    endHeading,
                    rotationTargets,
                    firstWaypoint,
                    secondWaypoint
            );
        });
    }

    private static PathPlannerPath getFirstIntakePath() {
        PathPlannerPath path = FieldConstants.isRight() ?
                goToPose(
                        alliancePose(AutonomousConstants.FIRST_RIGHT_END_INTAKE_POSE),
                        AutonomousConstants.INTAKE_CONSTRAINTS,
                        AutonomousConstants.END_PATH_VELOCITY,
                        Flippable.isRedAlliance() ? 0 : 180,
                        AutonomousConstants.FIRST_RIGHT_INTAKE_ROTATION_TARGETS,
                        alliancePose(AutonomousConstants.FIRST_RIGHT_MIDDLE_POSE)
                ) :

                goToPose(
                        alliancePose(AutonomousConstants.FIRST_LEFT_END_INTAKE_POSE),
                        AutonomousConstants.INTAKE_CONSTRAINTS,
                        AutonomousConstants.END_PATH_VELOCITY,
                        Flippable.isRedAlliance() ? 0 : 180,
                        AutonomousConstants.FIRST_LEFT_INTAKE_ROTATION_TARGETS,
                        alliancePose(AutonomousConstants.FIRST_LEFT_MIDDLE_POSE)
                );

        path.preventFlipping = true;
        Logger.recordOutput("Autonomous/firstIntakePath", path.getPathPoses().toArray(new Pose2d[0]));

        return path;
    }

    private static PathPlannerPath getSecondIntakePath() {
        PathPlannerPath path = FieldConstants.isRight() ?
                goToPose(
                        alliancePose(AutonomousConstants.SECOND_RIGHT_END_INTAKE_POSE),
                        AutonomousConstants.INTAKE_CONSTRAINTS,
                        AutonomousConstants.END_PATH_VELOCITY,
                        Flippable.isRedAlliance() ? 0 : 180,
                        AutonomousConstants.SECOND_RIGHT_INTAKE_ROTATION_TARGETS,
                        alliancePose(AutonomousConstants.SECOND_RIGHT_MIDDLE_POSE)
                ) :

                goToPose(
                        alliancePose(AutonomousConstants.SECOND_LEFT_END_INTAKE_POSE),
                        AutonomousConstants.INTAKE_CONSTRAINTS,
                        AutonomousConstants.END_PATH_VELOCITY,
                        Flippable.isRedAlliance() ? 0 : 180,
                        AutonomousConstants.SECOND_LEFT_INTAKE_ROTATION_TARGETS,
                        alliancePose(AutonomousConstants.SECOND_LEFT_MIDDLE_POSE));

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

    private static Pose2d alliancePose(Pose2d pose) {
        return Flippable.isRedAlliance() ? FlippingUtil.flipFieldPose(pose) : pose;
    }

    private static void setIntakeToFalse() {
        AutonomousConstants.IS_INTAKE_FIRST_AUTO = false;
    }

    private static void setScoreToFalse() {
        AutonomousConstants.IS_SCORE_FIRST_AUTO = false;
    }


    private static double headingAngle(Pose2d targetPose) {
         double headingAngle = Math.atan2(
                targetPose.getY() - RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getY(),
                targetPose.getX() - RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getX()
         );

         return headingAngle;
    }
}