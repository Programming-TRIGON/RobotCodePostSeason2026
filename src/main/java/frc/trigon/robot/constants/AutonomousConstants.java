package frc.trigon.robot.constants;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.pathfinding.Pathfinding;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import frc.trigon.lib.hardware.RobotHardwareStats;
import frc.trigon.lib.utilities.LocalADStarAK;
import frc.trigon.lib.utilities.flippable.Flippable;
import frc.trigon.robot.RobotContainer;
import frc.trigon.robot.commands.commandfactories.AutonomousCommands;
import frc.trigon.robot.commands.commandfactories.FuelIntakeCommands;
import frc.trigon.robot.commands.commandfactories.ShootingCommands;
import frc.trigon.robot.commands.commandfactories.autonomous.AutonomousGenerator;
import frc.trigon.robot.commands.commandfactories.autonomous.GeneralAutonomousCommands;
import frc.trigon.robot.subsystems.intake.IntakeCommands;
import frc.trigon.robot.subsystems.intake.IntakeConstants;
import frc.trigon.robot.subsystems.swerve.SwerveCommands;
import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import java.io.IOException;
import java.util.List;

/**
 * A class that contains the constants and configurations for everything related to the 15-second autonomous period at the start of the match.
 */
public class AutonomousConstants {
    public static final String DEFAULT_AUTO_NAME = "DefaultAutoName";
    public static final RobotConfig ROBOT_CONFIG = getRobotConfig();
    public static final double FEEDFORWARD_SCALAR = RobotHardwareStats.isSimulation()
            ? 0.3
            : 0.5;//TODO: Calibrate

    public static boolean IS_INTAKE_FIRST_AUTO = true;
    public static boolean IS_SCORE_FIRST_AUTO = true;

    public final static double
            END_PATH_VELOCITY = 0.0,
            END_GOTO_PATH_VELOCITY = 3.5,

            FIRST_STARTING_X_POSITION = 8.278,
            FIRST_STARTING_Y_POSITION = 1.536,
            FIRST_MIDDLE_X_POSITION = 7.691,
            FIRST_MIDDLE_Y_POSITION = 3.669,
            FIRST_END_X_POSITION = 6.226,
            FIRST_END_Y_POSITION = 0.611,

            SECOND_STARTING_X_POSITION = 8.9,
            SECOND_STARTING_Y_POSITION = 1.46,
            SECOND_MIDDLE_X_POSITION = 6.691,
            SECOND_MIDDLE_Y_POSITION = 3.39,
            SECOND_END_X_POSITION = 6.3,
            SECOND_END_Y_POSITION = 0.9,

            FIRST_STARTING_HEADING_ANGLE = 90.0,
            SECOND_STARTING_HEADING_ANGLE = 90.0,
            FIRST_END_HEADING_ANGLE = 0,
            SECOND_END_HEADING_ANGLE = 0,

            LEFT_FIRST_STARTING_HEADING_ANGLE = -90.0,
            LEFT_SECOND_STARTING_HEADING_ANGLE = -90.0,
            LEFT_FIRST_END_HEADING_ANGLE = 0,
            LEFT_SECOND_END_HEADING_ANGLE = 0,

            ENTER_RIGHT_TRENCH_X_POSITION = 13.5,
            ENTER_RIGHT_TRENCH_Y_POSITION = 7.4,
            EXIT_RIGHT_TRENCH_X_POSITION = 10.4,
            EXIT_RIGHT_TRENCH_Y_POSITION = 7.4,

            ENTER_LEFT_TRENCH_X_POSITION = 13.5,
            ENTER_LEFT_TRENCH_Y_POSITION = 0.64,
            EXIT_LEFT_TRENCH_X_POSITION = 10.4,
            EXIT_LEFT_TRENCH_Y_POSITION = 0.64,

            RIGHT_SCORING_X_POSITION = 14,
            RIGHT_SCORING_Y_POSITION = 1.25,

            LEFT_SCORING_X_POSITION = 14,
            LEFT_SCORING_Y_POSITION = 7,

            RIGHT_SCORING_END_HEADING = 0,
            LEFT_SCORING_END_HEADING =  0,

            HEADING_ANGLE_FROM_ALLIANCE_ZONE = 180,
            HEADING_ANGLE_TO_ALLIANCE_ZONE = 180;

    private final static double
            INTAKE_MAX_VELOCITY_MPS = 3.5,
            INTAKE_MAX_ACCELERATION_MPSSQ = 2,
            INTAKE_MAX_ANGULAR_VELOCITY_PER_SEC = 2 * Math.PI,
            INTAKE_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ = 2 * Math.PI;

    private final static double
            GOTO_INTAKE_MAX_VELOCITY_MPS = 4.0,
            GOTO_INTAKE_MAX_ACCELERATION_MPSSQ = 3.0,
            GOTO_INTAKE_MAX_ANGULAR_VELOCITY_PER_SEC = 1.5 * Math.PI,
            GOTO_INTAKE_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ = 3.5 * Math.PI;

    private final static double
            SCORE_MAX_VELOCITY_MPS = 4.0,
            SCORE_MAX_ACCELERATION_MPSSQ = 3.0,
            SCORE_MAX_ANGULAR_VELOCITY_PER_SEC = 1.5 * Math.PI,
            SCORE_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ = 3.5 * Math.PI;

    private final static double
            SLOW_PATH_MAX_VELOCITY_MPS = 1.5,
            SLOW_PATH_MAX_ACCELERATION_MPSSQ = 1,
            SLOW_PATH_MAX_ANGULAR_VELOCITY_PER_SEC = 1 * Math.PI,
            SLOW_PATH_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ = 1 * Math.PI;


    public static final PathConstraints INTAKE_CONSTRAINTS = new PathConstraints(
            INTAKE_MAX_VELOCITY_MPS,
            INTAKE_MAX_ACCELERATION_MPSSQ,
            INTAKE_MAX_ANGULAR_VELOCITY_PER_SEC,
            INTAKE_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ
    );

    public static final PathConstraints GOTO_INTAKE_CONSTRAINTS = new PathConstraints(
            GOTO_INTAKE_MAX_VELOCITY_MPS,
            GOTO_INTAKE_MAX_ACCELERATION_MPSSQ,
            GOTO_INTAKE_MAX_ANGULAR_VELOCITY_PER_SEC,
            GOTO_INTAKE_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ
    );

    public static final PathConstraints SCORING_CONSTRAINTS = new PathConstraints(
            SCORE_MAX_VELOCITY_MPS,
            SCORE_MAX_ACCELERATION_MPSSQ,
            SCORE_MAX_ANGULAR_VELOCITY_PER_SEC,
            SCORE_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ
    );

    public static final PathConstraints SLOW_PATH_CONSTRAINTS = new PathConstraints(
            SLOW_PATH_MAX_VELOCITY_MPS,
            SLOW_PATH_MAX_ACCELERATION_MPSSQ,
            SLOW_PATH_MAX_ANGULAR_VELOCITY_PER_SEC,
            SLOW_PATH_MAX_ANGULAR_ACCELERATION_RAD_PER_SEC_SQ
    );

    public static Pose2d END_RIGHT_POSE_FOR_GOTO_FIRST_INTAKE_POSE = new Pose2d(FIRST_STARTING_X_POSITION, FIRST_STARTING_Y_POSITION, Rotation2d.fromDegrees(FIRST_STARTING_HEADING_ANGLE)),
            END_RIGHT_POSE_FOR_GOTO_SECOND_INTAKE_POSE = new Pose2d(SECOND_STARTING_X_POSITION, SECOND_STARTING_Y_POSITION, Rotation2d.fromDegrees(SECOND_STARTING_HEADING_ANGLE)),
            END_LEFT_POSE_FOR_GOTO_FIRST_INTAKE_POSE = FieldConstants.mirror(END_RIGHT_POSE_FOR_GOTO_FIRST_INTAKE_POSE, Rotation2d.fromDegrees(LEFT_FIRST_STARTING_HEADING_ANGLE)),
            END_LEFT_POSE_FOR_GOTO_SECOND_INTAKE_POSE = FieldConstants.mirror(END_RIGHT_POSE_FOR_GOTO_SECOND_INTAKE_POSE, Rotation2d.fromDegrees(LEFT_SECOND_STARTING_HEADING_ANGLE)),

            RIGHT_TRENCH_ENTRANCE_POSE = new Pose2d(ENTER_RIGHT_TRENCH_X_POSITION, ENTER_RIGHT_TRENCH_Y_POSITION, Rotation2d.fromDegrees(HEADING_ANGLE_FROM_ALLIANCE_ZONE)),
            RIGHT_TRENCH_EXIT_POSE = new Pose2d(EXIT_RIGHT_TRENCH_X_POSITION, EXIT_RIGHT_TRENCH_Y_POSITION, Rotation2d.fromDegrees(HEADING_ANGLE_FROM_ALLIANCE_ZONE)),

            LEFT_TRENCH_ENTRANCE_POSE = new Pose2d(ENTER_LEFT_TRENCH_X_POSITION, ENTER_LEFT_TRENCH_Y_POSITION, Rotation2d.fromDegrees(HEADING_ANGLE_TO_ALLIANCE_ZONE)),
            LEFT_TRENCH_EXIT_POSE = new Pose2d(EXIT_LEFT_TRENCH_X_POSITION, EXIT_LEFT_TRENCH_Y_POSITION, Rotation2d.fromDegrees(HEADING_ANGLE_TO_ALLIANCE_ZONE)),

            FIRST_RIGHT_END_INTAKE_POSE = new Pose2d(FIRST_END_X_POSITION, FIRST_END_Y_POSITION, Rotation2d.fromDegrees(FIRST_END_HEADING_ANGLE)),
            FIRST_LEFT_END_INTAKE_POSE = FieldConstants.mirror(FIRST_RIGHT_END_INTAKE_POSE, Rotation2d.fromDegrees(LEFT_FIRST_END_HEADING_ANGLE)),

            SECOND_RIGHT_END_INTAKE_POSE = new Pose2d(SECOND_END_X_POSITION, SECOND_END_Y_POSITION, Rotation2d.fromDegrees(SECOND_END_HEADING_ANGLE)),
            SECOND_LEFT_END_INTAKE_POSE = FieldConstants.mirror(SECOND_RIGHT_END_INTAKE_POSE, Rotation2d.fromDegrees(LEFT_SECOND_END_HEADING_ANGLE)),

            FIRST_RIGHT_MIDDLE_POSE = new Pose2d(FIRST_MIDDLE_X_POSITION, FIRST_MIDDLE_Y_POSITION, Rotation2d.fromDegrees(180)),
            FIRST_LEFT_MIDDLE_POSE = FieldConstants.mirror(FIRST_RIGHT_MIDDLE_POSE, Rotation2d.fromDegrees(-180)),

            SECOND_RIGHT_MIDDLE_POSE = new Pose2d(SECOND_MIDDLE_X_POSITION, SECOND_MIDDLE_Y_POSITION, Rotation2d.fromDegrees(180)),
            SECOND_LEFT_MIDDLE_POSE = FieldConstants.mirror(SECOND_RIGHT_MIDDLE_POSE, Rotation2d.fromDegrees(-180)),

            RIGHT_SCORING_POSE = new Pose2d(RIGHT_SCORING_X_POSITION, RIGHT_SCORING_Y_POSITION, Rotation2d.fromDegrees(RIGHT_SCORING_END_HEADING)),
            LEFT_SCORING_POSE = new Pose2d(LEFT_SCORING_X_POSITION, LEFT_SCORING_Y_POSITION, Rotation2d.fromDegrees(LEFT_SCORING_END_HEADING));

    public static final List<RotationTarget>
            FIRST_RIGHT_INTAKE_ROTATION_TARGETS = List.of(new RotationTarget(0.5, Rotation2d.fromDegrees(-100)), new RotationTarget(1.0, Rotation2d.fromDegrees(15)), new RotationTarget(1.5, Rotation2d.fromDegrees(80))),
            FIRST_LEFT_INTAKE_ROTATION_TARGETS = List.of(new RotationTarget(0.5, Rotation2d.fromDegrees(100)), new RotationTarget(1.0, Rotation2d.fromDegrees(-15)), new RotationTarget(1.5, Rotation2d.fromDegrees(-80))),

            SECOND_RIGHT_INTAKE_ROTATION_TARGETS = List.of(new RotationTarget(0.5, Rotation2d.fromDegrees(-87)), new RotationTarget(1.0, Rotation2d.fromDegrees(46)), new RotationTarget(1.5, Rotation2d.fromDegrees(99))),
            SECOND_LEFT_INTAKE_ROTATION_TARGETS = List.of(new RotationTarget(0.5, Rotation2d.fromDegrees(87)), new RotationTarget(1.0, Rotation2d.fromDegrees(-46)), new RotationTarget(1.5, Rotation2d.fromDegrees(-99))),

//            RIGHT_SCORING_ROTATION_TARGETS = List.of(new RotationTarget(1.0, Rotation2d.fromDegrees(GeneralAutonomousCommands.SHOULD_DO_FAST_AUTONOMOUS.get() ? 180 : 0)), new RotationTarget(2.0, Rotation2d.fromDegrees(GeneralAutonomousCommands.SHOULD_DO_FAST_AUTONOMOUS.get() ? 180 : 0))),
//            LEFT_SCORING_ROTATION_TARGETS =  List.of(new RotationTarget(1.0, Rotation2d.fromDegrees(GeneralAutonomousCommands.SHOULD_DO_FAST_AUTONOMOUS.get() ? 180 : 0)), new RotationTarget(2.0, Rotation2d.fromDegrees(GeneralAutonomousCommands.SHOULD_DO_FAST_AUTONOMOUS.get() ? 180 : 0))),

            FIXED_SCORING_ROTATION_TARGET = List.of();

    public static final double
            SHORT_SCORING_TIMEOUT_SECONDS = 3,
            NORMAL_SCORING_TIMEOUT_SECONDS = 5,
            NORMAL_DELIVERY_TIMEOUT = 4,
            NORMAL_INTAKE_TIMEOUT = 5,
            AUTONOMOUS_SHOOTING_DURATION_SECONDS = 4;

    public static final PathConstraints
            DRIVE_IN_AUTONOMOUS_CONSTRAINTS = new PathConstraints(3, 3.3, Units.degreesToRadians(500), Units.degreesToRadians(900)),
            SHOOT_PRELOAD_BEFORE_NEUTRAL_ZONE_DRIVE_CONSTRAINTS = new PathConstraints(0.2, 0.3, Units.degreesToRadians(100), Units.degreesToRadians(100)),
            DRIVE_SLOWLY_IN_AUTONOMOUS_CONSTRAINTS = new PathConstraints(1.5, 1, Units.degreesToRadians(100), Units.degreesToRadians(100));

    private static final PIDConstants
            AUTO_TRANSLATION_PID_CONSTANTS = RobotHardwareStats.isSimulation() ?
            new PIDConstants(0, 0, 0) :
            new PIDConstants(0, 0, 0),
            AUTO_ROTATION_PID_CONSTANTS = RobotHardwareStats.isSimulation() ?
                    new PIDConstants(0, 0, 0) :
                    new PIDConstants(0, 0, 0);

    private static final PPHolonomicDriveController AUTO_PATH_FOLLOWING_CONTROLLER = new PPHolonomicDriveController(
            AUTO_TRANSLATION_PID_CONSTANTS,
            AUTO_ROTATION_PID_CONSTANTS
    );

    /**
     * Initializes PathPlanner. This needs to be called before any PathPlanner function can be used.
     */
    public static void init() {
        Pathfinding.setPathfinder(new LocalADStarAK());
        CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
        configureAutoBuilder();
        registerCommands();
        AutonomousGenerator.init();
    }

    private static void configureAutoBuilder() {
        AutoBuilder.configure(
                RobotContainer.ROBOT_POSE_ESTIMATOR::getEstimatedRobotPose,
                RobotContainer.ROBOT_POSE_ESTIMATOR::resetPose,
                RobotContainer.SWERVE::getSelfRelativeChassisSpeeds,
                RobotContainer.SWERVE::drivePathPlanner,
                AUTO_PATH_FOLLOWING_CONTROLLER,
                ROBOT_CONFIG,
                Flippable::isRedAlliance,
                RobotContainer.SWERVE
        );
    }

    private static RobotConfig getRobotConfig() {
        try {
            return RobotConfig.fromGUISettings();
        } catch (IOException | ParseException e) {
            throw new RuntimeException(e);
        }
    }

    private static void registerCommands() {
        NamedCommands.registerCommand("IntakeCommand", IntakeCommands.getSafeSetTargetStateCommand(IntakeConstants.IntakeState.POWERED_OPEN).withTimeout(1));
        NamedCommands.registerCommand("ShootCommand", ShootingCommands.getAutonomousShootingAtHubCommand().withTimeout(3));
        NamedCommands.registerCommand("CollectCommand", FuelIntakeCommands.getOpenIntakeWhenHopperReadyCommand(IntakeConstants.IntakeState.POWERED_OPEN));
        NamedCommands.registerCommand("FirstCollectCommand", IntakeCommands.getSetTargetStateCommand(IntakeConstants.IntakeState.AUTONOMOUS_INTAKE));
        NamedCommands.registerCommand("DoubleSwipeShootCommand", AutonomousCommands.getTimedScoreCommand(AUTONOMOUS_SHOOTING_DURATION_SECONDS));
        NamedCommands.registerCommand("DoubleSwipePrepareForShootCommand", ShootingCommands.getPrepareForDoubleSwipeFixedAutonomousShootingCommand());
        NamedCommands.registerCommand("BasicShootCommand", ShootingCommands.getBasicFixedAutonomousShootingCommand());
        NamedCommands.registerCommand("PushFuelCommand", AutonomousCommands.getPushFuelWithIntakeCommand());
        NamedCommands.registerCommand("PrepareForShootingCommand", ShootingCommands.getPrepareForShootingCommand());
        NamedCommands.registerCommand("ShootCommand", ShootingCommands.getAutonomousShootingAtHubCommand().withTimeout(3));
        NamedCommands.registerCommand("InitializeDriveCommand", new InstantCommand(() -> RobotContainer.SWERVE.initializeDrive(true)));
        NamedCommands.registerCommand(
                "WaitForIntakeToOpenCommand",
                new ParallelCommandGroup(
                        FuelIntakeCommands.getOpenIntakeWhenHopperReadyCommand(IntakeConstants.IntakeState.POWERED_OPEN),
                        SwerveCommands.getClosedLoopFieldRelativeDriveCommand(
                                () -> 0,
                                () -> 0,
                                () -> 0
                        )
                ).until(RobotContainer.INTAKE::atTargetState)
        );
    }
}