package frc.trigon.robot.commands.commandfactories;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.event.BooleanEvent;
import edu.wpi.first.wpilibj2.command.*;
import frc.trigon.lib.utilities.flippable.FlippableRotation2d;
import frc.trigon.lib.utilities.flippable.FlippableTranslation2d;
import frc.trigon.robot.RobotContainer;
import frc.trigon.robot.commands.CommandConstants;
import frc.trigon.robot.constants.FieldConstants;
import frc.trigon.robot.constants.OperatorConstants;
import frc.trigon.robot.misc.TrenchDetection;
import frc.trigon.robot.misc.matchtracker.MatchTracker;
import frc.trigon.robot.misc.shootingcalculations.ShootingCalculations;
import frc.trigon.robot.misc.shootingcalculations.ShootingState;
import frc.trigon.robot.subsystems.hood.HoodCommands;
import frc.trigon.robot.subsystems.hood.HoodConstants;
import frc.trigon.robot.subsystems.hopper.HopperCommands;
import frc.trigon.robot.subsystems.hopper.HopperConstants;
import frc.trigon.robot.subsystems.indexer.IndexerCommands;
import frc.trigon.robot.subsystems.indexer.IndexerConstants;
import frc.trigon.robot.subsystems.intake.IntakeCommands;
import frc.trigon.robot.subsystems.intake.IntakeConstants;
import frc.trigon.robot.subsystems.loader.LoaderCommands;
import frc.trigon.robot.subsystems.loader.LoaderConstants;
import frc.trigon.robot.subsystems.shooter.ShooterCommands;
import frc.trigon.robot.subsystems.shooter.ShooterConstants;
import frc.trigon.robot.subsystems.swerve.SwerveCommands;
import frc.trigon.robot.subsystems.swerve.SwerveConstants;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class ShootingCommands {
    private static final ShootingCalculations SHOOTING_CALCULATIONS = ShootingCalculations.getInstance();
    private static FixedShootingPosition TARGET_FIXED_SHOOTING_AT_HUB_STATE = FixedShootingPosition.LEFT_TRENCH;
    private static boolean IS_SWERVE_LOCKED_WHILE_SHOOTING = false;
    public static final LoggedNetworkBoolean SHOULD_OVERRIDE_GAME_DATA = new LoggedNetworkBoolean("/SmartDashboard/MatchTracker/IsGameDataOverridden", false);
    public static final LoggedNetworkBoolean SHOULD_OVERRIDE_SWERVE_AIM = new LoggedNetworkBoolean("/SmartDashboard/IsSwerveAimOverridden", false);
    public static final LoggedNetworkBoolean SHOULD_OVERRIDE_FIXED_SHOOTING_SWERVE_AIM = new LoggedNetworkBoolean("/SmartDashboard/IsFixedSwerveAimOverridden", true);
    private static final BooleanEvent SHOULD_STOP_SHOOTING = new BooleanEvent(CommandScheduler.getInstance().getActiveButtonLoop(), () -> !isReadyForShooting(() -> SHOOTING_CALCULATIONS.getCurrentTargetShootingLocation().isDelivery)).debounce(0.2);
    private static final BooleanEvent SHOULD_STOP_FIXED_SHOOTING_AT_HUB = new BooleanEvent(CommandScheduler.getInstance().getActiveButtonLoop(), () -> !isReadyForFixedShootingAtHub()).debounce(0.2);
    private static final BooleanEvent SHOULD_STOP_FIXED_DELIVERY = new BooleanEvent(CommandScheduler.getInstance().getActiveButtonLoop(), () -> !isReadyForFixedDelivery()).debounce(0.2);

    public static Command getShootingMapCalibrationCommand() {
        return new ParallelCommandGroup(
                HoodCommands.getDebuggingCommand(),
                ShooterCommands.getBoostedDebuggingCommand(),
                GeneralCommands.runWhen(
                        new ParallelCommandGroup(
                                IndexerCommands.getDebuggingCommand(),
                                LoaderCommands.getDebuggingCommand()
                        ).beforeStarting(ShooterCommands.getStartBoostTimerCommand()),
                        () -> RobotContainer.HOOD.atTargetAngle() && RobotContainer.SHOOTER.atTargetVelocity()
                ).repeatedly()
        );
    }

    public static Command getShootingCommand() {
        return new InstantCommand(ShootingCommands::updateShootingCalculations).andThen(
                new ParallelCommandGroup(
                        getUpdateShootingCalculationsCommand(),
                        getLoadForShootingWhenReadyCommand(() -> SHOOTING_CALCULATIONS.getCurrentTargetShootingLocation().isDelivery),
                        new RunCommand(() -> Logger.recordOutput("ShootingCalculations/IsReady", isReadyForShooting(() -> SHOOTING_CALCULATIONS.getCurrentTargetShootingLocation().isDelivery))),
                        getSetTargetShootingLocationCommand(),
                        getAimOrLockSwerveCommand(
                                () -> getAimSwerveWithOverrideCommand(() -> SHOOTING_CALCULATIONS.getTargetShootingState().targetFieldRelativeYaw()),
                                () -> SHOOTING_CALCULATIONS.getTargetShootingState().targetFieldRelativeYaw(),
                                SHOULD_OVERRIDE_SWERVE_AIM
                        ),
                        getAimHoodWhenHopperReadyCommand(ShootingCommands::getAimHoodForShootingCommand),
                        ShooterCommands.getBoostedAimForShootingCommand(),
                        getIntakeSequenceWhileShootingCommand()
//                        getHopperSequenceWhileShootingCommand()

                )
        ).beforeStarting(
                () -> CommandConstants.setSwerveSpeedMultiplier(CommandConstants.SHOOTING_SWERVE_SPEED_MULTIPLIER)
        ).finallyDo(
                () -> CommandConstants.setSwerveSpeedMultiplier(CommandConstants.DEFAULT_SWERVE_SPEED_MULTIPLIER)
        );
    }

    public static Command getAutonomousShootingAtHubCommand() {
        return new InstantCommand(ShootingCommands::updateShootingCalculations).andThen(
                new ParallelCommandGroup(
                        getUpdateShootingCalculationsCommand(),
                        getLoadForShootingWhenReadyCommand(() -> false),
                        new RunCommand(() -> Logger.recordOutput("ShootingCalculations/IsReady", isReadyForShooting(() -> false))),
                        new InstantCommand(() -> SHOOTING_CALCULATIONS.setTargetShootingLocation(ShootingCalculations.TargetShootingLocation.HUB)),
                        getAimSwerveCommand(() -> SHOOTING_CALCULATIONS.getTargetShootingState().targetFieldRelativeYaw()),
                        getAimHoodWhenHopperReadyCommand(ShootingCommands::getAimHoodForShootingCommand),
                        ShooterCommands.getAimForShootingCommand()
                )
        );
    }

    public static Command getFixedShootingAtHubCommand() {
        return new ParallelCommandGroup(
                ShooterCommands.getBoostedSetTargetVelocityCommand(() -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetShootingVelocityMetersPerSecond, () -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetBoostMultiplier),
                getLoadForFixedShootingAtHubWhenReadyCommand(),
                new RunCommand(() -> Logger.recordOutput("ShootingCalculations/IsReady", isReadyForFixedShootingAtHub())),
                getAimHoodWhenHopperReadyCommand(() -> getAimHoodForFixedShootingCommand(() -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetPitch)),
//                GeneralCommands.getContinuousConditionalCommand(
//                        SwerveCommands.getLockSwerveCommand(),
//                        getAimSwerveWithOverrideCommand(() -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetFieldRelativeYaw.get()),
//                        () -> OperatorConstants.DRIVER_CONTROLLER.getLeftY() == 0 && OperatorConstants.DRIVER_CONTROLLER.getLeftX() == 0 && !RobotContainer.SWERVE.isMoving() && RobotContainer.SWERVE.atAngle(TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetFieldRelativeYaw)
//                ),
                getAimOrLockSwerveCommand(
                        () -> getAimFixedSwerveWithOverrideCommand(() -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetFieldRelativeYaw.get()),
                        () -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetFieldRelativeYaw.get(),
                        () -> true
                ),
                new RunCommand(() -> Logger.recordOutput("ShootingCalculations/FixedShootingAtHubState", TARGET_FIXED_SHOOTING_AT_HUB_STATE.name())),
                getIntakeSequenceWhileShootingCommand()
        );
    }

    /**
     * Aims the swerve while shooting, and locks the wheels in an X formation while the driver holds {@link OperatorConstants#LOCK_SWERVE_TRIGGER} (Y) without moving the sticks.
     * This prevents defense from pushing the robot while it's shooting, without interrupting the shooting command like a separate lock command would.
     * If shouldLockWithoutAiming is true (fixed shooting, or the driver aims manually), holding Y locks right away.
     * Otherwise, the robot keeps aiming until it's at the target angle and only then locks,
     * and if it gets knocked off the target angle while locked, it re-aims and locks again.
     *
     * @param aimCommand                     the command that aims the swerve (or drives manually when the aim is overridden)
     * @param targetFieldRelativeYawSupplier the target field relative yaw the aim command aims at
     * @param shouldLockWithoutAiming        whether to lock as soon as Y is pressed, without waiting for the robot to be aimed
     * @return the command
     */
    private static Command getAimOrLockSwerveCommand(Supplier<Command> aimCommand, Supplier<Rotation2d> targetFieldRelativeYawSupplier, BooleanSupplier shouldLockWithoutAiming) {
        return GeneralCommands.getContinuousConditionalCommand(
                SwerveCommands.getLockSwerveCommand(),
                aimCommand.get(),
                () -> shouldLockSwerve(targetFieldRelativeYawSupplier, shouldLockWithoutAiming)
        ).beforeStarting(
                () -> IS_SWERVE_LOCKED_WHILE_SHOOTING = false
        ).finallyDo(
                () -> IS_SWERVE_LOCKED_WHILE_SHOOTING = false
        );
    }

    /**
     * Updates and returns whether the swerve should be locked while shooting.
     * The lock only happens while Y is held and the sticks are centered.
     * Unless locking without aiming, the robot must be still and at the target angle to lock, and unlocks to re-aim if it gets knocked off the target angle.
     * The angle check is the same one used to decide if we're ready to shoot, so the robot is never locked while not ready to feed.
     *
     * @param targetFieldRelativeYawSupplier the target field relative yaw
     * @param shouldLockWithoutAiming        whether to lock as soon as Y is pressed, without waiting for the robot to be aimed
     * @return whether the swerve should be locked
     */
    private static boolean shouldLockSwerve(Supplier<Rotation2d> targetFieldRelativeYawSupplier, BooleanSupplier shouldLockWithoutAiming) {
        final Rotation2d targetFieldRelativeYaw = targetFieldRelativeYawSupplier.get();

        if (!OperatorConstants.LOCK_SWERVE_TRIGGER.getAsBoolean())
            IS_SWERVE_LOCKED_WHILE_SHOOTING = false;
        else if (shouldLockWithoutAiming.getAsBoolean())
            IS_SWERVE_LOCKED_WHILE_SHOOTING = true;
        else if (!RobotContainer.SWERVE.atAngle(new FlippableRotation2d(targetFieldRelativeYaw, false)))
            IS_SWERVE_LOCKED_WHILE_SHOOTING = false;
        else if (!IS_SWERVE_LOCKED_WHILE_SHOOTING)
            IS_SWERVE_LOCKED_WHILE_SHOOTING = !RobotContainer.SWERVE.isMoving();

        Logger.recordOutput("ShootingCalculations/SwerveLock/IsLocked", IS_SWERVE_LOCKED_WHILE_SHOOTING);
        Logger.recordOutput("ShootingCalculations/SwerveLock/RotationErrorDegrees", getRotationErrorDegrees(targetFieldRelativeYaw));
        return IS_SWERVE_LOCKED_WHILE_SHOOTING;
    }

    private static double getRotationErrorDegrees(Rotation2d targetFieldRelativeYaw) {
        final Rotation2d currentRotation = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getRotation();
        return Math.abs(targetFieldRelativeYaw.minus(currentRotation).getDegrees());
    }

    public static Command getFixedDeliveryShootingCommand() {
        return new ParallelCommandGroup(
                ShooterCommands.getBoostedSetTargetVelocityCommand(() -> ShooterConstants.FIXED_DELIVERY_SHOOTING_SHOOTER_VELOCITY_METERS_PER_SECOND, () -> ShooterConstants.FIXED_DELIVERY_SHOOTING_BOOST_MULTIPLIER),
                getLoadForFixedDeliveryWhenReadyCommand(),
                new RunCommand(() -> Logger.recordOutput("ShootingCalculations/IsReady", isReadyForFixedDelivery())),
                getAimHoodWhenHopperReadyCommand(() -> getAimHoodForFixedShootingCommand(() -> HoodConstants.FIXED_DELIVERY_SHOOTING_HOOD_PITCH)),
                getAimOrLockSwerveCommand(
                        () -> getAimSwerveWithOverrideCommand(SwerveConstants.FIXED_DELIVERY_TARGET_FIELD_RELATIVE_YAW::get),
                        SwerveConstants.FIXED_DELIVERY_TARGET_FIELD_RELATIVE_YAW::get,
                        () -> true
                ),
                getIntakeSequenceWhileShootingCommand()
        );
    }

    public static Command getSetFixedShootingStateCommand(FixedShootingPosition targetState) {
        return new InstantCommand(() -> {
            setTargetFixedShootingAtHubState(targetState);
            Logger.recordOutput("ShootingCalculations/FixedShootingAtHubState", targetState.name());
        }).ignoringDisable(true);
    }

    public static Command getSetClosestTrenchCommand() {
        return new InstantCommand(() -> {
            final FixedShootingPosition target = getClosestTrench();
            setTargetFixedShootingAtHubState(target);
            Logger.recordOutput("ShootingCalculations/FixedShootingAtHubState", target.name());
        }).ignoringDisable(true);
    }

    public static Command getSetClosestSideOfTowerCommand() {
        return new InstantCommand(() -> {
            final FixedShootingPosition target = getClosestSideOfTower();
            setTargetFixedShootingAtHubState(target);
            Logger.recordOutput("ShootingCalculations/FixedShootingAtHubState", target.name());
        }).ignoringDisable(true);
    }

    public static Command getResetPoseToFixedShootingLocationCommand() {
        return new InstantCommand(
                () -> RobotContainer.ROBOT_POSE_ESTIMATOR.resetPose(new Pose2d(TARGET_FIXED_SHOOTING_AT_HUB_STATE.resetPose.get(), RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getRotation()))
        ).ignoringDisable(true);
    }

    public static Command getPrepareForShootingCommand() {
        return new InstantCommand(ShootingCommands::updateShootingCalculations).andThen(
                new ParallelCommandGroup(
                        getUpdateShootingCalculationsCommand(),
                        getAimHoodWhenHopperReadyCommand(ShootingCommands::getAimHoodForShootingCommand),
                        ShooterCommands.getAimForShootingCommand()
                )
        );
    }

    public static Command getPrepareForFixedShootingCommand() {
        return new ParallelCommandGroup(
                getAimHoodWhenHopperReadyCommand(() -> HoodCommands.getSetTargetAngleCommand(() -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetPitch)),
                ShooterCommands.getSetTargetVelocityCommand(() -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetShootingVelocityMetersPerSecond),
                getAimOrLockSwerveCommand(
                        () -> getAimSwerveWithOverrideCommand(() -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetFieldRelativeYaw.get()),
                        () -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetFieldRelativeYaw.get(),
                        () -> true
                ),
                new RunCommand(() -> Logger.recordOutput("ShootingCalculations/IsReady", isReadyForFixedShootingAtHub())),
                new RunCommand(() -> Logger.recordOutput("ShootingCalculations/FixedShootingAtHubState", TARGET_FIXED_SHOOTING_AT_HUB_STATE.name()))
        );
    }

    public static Command getBasicFixedAutonomousShootingCommand() {
        return new ParallelCommandGroup(
                SwerveCommands.getClosedLoopFieldRelativeDriveCommand(
                        () -> 0.0,
                        () -> 0.0,
                        () -> getAutonomousBasicPosition().targetFieldRelativeYaw
                ),
                GeneralCommands.getContinuousConditionalCommand(
                        HoodCommands.getRestCommand(),
                        getAimHoodWhenHopperReadyCommand(() -> HoodCommands.getSetTargetAngleCommand(() -> getAutonomousBasicPosition().targetPitch)),
                        TrenchDetection::isHoodInTrenchZone
                ),
                LoaderCommands.getSetTargetStateCommand(LoaderConstants.LoaderState.LOAD_FOR_SHOOTING),
                ShooterCommands.getSetTargetVelocityCommand(() -> getAutonomousBasicPosition().targetShootingVelocityMetersPerSecond),
                GeneralCommands.getContinuousConditionalCommand(
                        IndexerCommands.getSetTargetStateCommand(IndexerConstants.IndexerState.LOAD_FOR_SHOOTING),
                        IndexerCommands.getSetTargetStateCommand(IndexerConstants.IndexerState.REST),
                        () -> RobotContainer.HOOD.atAngle(getAutonomousBasicPosition().targetPitch) &&
                                RobotContainer.SHOOTER.atVelocity(getAutonomousBasicPosition().targetShootingVelocityMetersPerSecond)
                )
        );
    }

    public static Command getDoubleSwipeFixedAutonomousShootingCommand() {
        return new ParallelCommandGroup(
                SwerveCommands.getClosedLoopFieldRelativeDriveCommand(
                        () -> 0.0,
                        () -> 0.0,
                        () -> getAutonomousDoubleSwipePosition().targetFieldRelativeYaw
                ),
                GeneralCommands.getContinuousConditionalCommand(
                        HoodCommands.getRestCommand(),
                        getAimHoodWhenHopperReadyCommand(() -> HoodCommands.getSetTargetAngleCommand(() -> getAutonomousDoubleSwipePosition().targetPitch)),
                        TrenchDetection::isHoodInTrenchZone
                ),
                LoaderCommands.getSetTargetStateCommand(LoaderConstants.LoaderState.LOAD_FOR_SHOOTING),
                ShooterCommands.getSetTargetVelocityCommand(() -> getAutonomousDoubleSwipePosition().targetShootingVelocityMetersPerSecond),
                GeneralCommands.getContinuousConditionalCommand(
                        IndexerCommands.getSetTargetStateCommand(IndexerConstants.IndexerState.LOAD_FOR_SHOOTING),
                        IndexerCommands.getSetTargetStateCommand(IndexerConstants.IndexerState.REST),
                        () -> RobotContainer.HOOD.atAngle(getAutonomousDoubleSwipePosition().targetPitch) &&
                                RobotContainer.LOADER.atVelocity(getAutonomousDoubleSwipePosition().targetShootingVelocityMetersPerSecond) &&
                                RobotContainer.SHOOTER.atVelocity(getAutonomousDoubleSwipePosition().targetShootingVelocityMetersPerSecond)
                )
        );
    }

    public static Command getPrepareForDoubleSwipeFixedAutonomousShootingCommand() {
        return new ParallelCommandGroup(
                GeneralCommands.getContinuousConditionalCommand(
                        HoodCommands.getRestCommand(),
                        getAimHoodWhenHopperReadyCommand(() -> HoodCommands.getSetTargetAngleCommand(() -> getAutonomousDoubleSwipePosition().targetPitch)),
                        TrenchDetection::isHoodInTrenchZone
                ),
                ShooterCommands.getSetTargetVelocityCommand(() -> getAutonomousDoubleSwipePosition().targetShootingVelocityMetersPerSecond),
                new RunCommand(() -> Logger.recordOutput("ShootingCalculations/FixedShootingAtHubState", getAutonomousDoubleSwipePosition()))
        );
    }

    private static FixedShootingPosition getAutonomousDoubleSwipePosition() {
        return AutonomousCommands.IS_AUTO_LEFT_SIDE
                ? FixedShootingPosition.AUTONOMOUS_DOUBLE_SWIPE_LEFT
                : FixedShootingPosition.AUTONOMOUS_DOUBLE_SWIPE_RIGHT;
    }

    private static FixedShootingPosition getAutonomousBasicPosition() {
        return FixedShootingPosition.AUTONOMOUS_BASIC_LEFT;
//        return AutonomousCommands.IS_AUTO_LEFT_SIDE
//                ? FixedShootingPosition.AUTONOMOUS_BASIC_LEFT
//                : FixedShootingPosition.AUTONOMOUS_BASIC_RIGHT;
    }

    public static RepeatCommand getIntakeSequenceWhileShootingCommand() {
        return new SequentialCommandGroup(
                FuelIntakeCommands.getOpenIntakeWhenHopperReadyCommand(IntakeConstants.IntakeState.POWERED_OPEN).until(OperatorConstants.CLOSE_INTAKE_WHILE_SHOOTING_TRIGGER),
                FuelIntakeCommands.getCloseIntakeWhileShootingCommand().onlyWhile(OperatorConstants.CLOSE_INTAKE_WHILE_SHOOTING_TRIGGER)
        ).repeatedly();
    }

    public static Command getHopperSequenceWhileShootingCommand() {
        return GeneralCommands.getContinuousConditionalCommand(
                HopperCommands.getSetTargetStateCommand(HopperConstants.HopperState.AGITATE),
                HopperCommands.getSetTargetStateCommand(HopperConstants.HopperState.OPEN),
                () -> IntakeCommands.IS_STUCK_ON_HOPPER.getAsBoolean() && RobotContainer.INTAKE.isPastMinimumAngleForHopperToAgitate()
        );
    }

    public static Command getEnableFixedOverrideSwerveAimCommand() {
        return new InstantCommand(ShootingCommands::enableOverrideSwerveAim).ignoringDisable(true);
    }

    public static Command getDisableFixedOverrideSwerveAimCommand() {
        return new InstantCommand(ShootingCommands::disableOverrideSwerveAim).ignoringDisable(true);
    }

    private static Command getLoadForFixedShootingAtHubWhenReadyCommand() {
        return GeneralCommands.runWhen(
                getLoadForFixedShootingCommand(false).until(SHOULD_STOP_FIXED_SHOOTING_AT_HUB.and(OperatorConstants.LOAD_NOW_TRIGGER.negate())),
                () -> ShootingCommands.isReadyForFixedShootingAtHub() || OperatorConstants.LOAD_NOW_TRIGGER.getAsBoolean()
        ).repeatedly();
    }

    private static Command getLoadForFixedDeliveryWhenReadyCommand() {
        return GeneralCommands.runWhen(
                getLoadForFixedShootingCommand(true).until(SHOULD_STOP_FIXED_DELIVERY.and(OperatorConstants.LOAD_NOW_TRIGGER.negate())),
                () -> ShootingCommands.isReadyForFixedDelivery() || OperatorConstants.LOAD_NOW_TRIGGER.getAsBoolean()
        ).repeatedly();
    }

    private static Command getLoadForShootingWhenReadyCommand(BooleanSupplier isDelivery) {
        return GeneralCommands.runWhen(
                getLoadForShootingCommand(isDelivery)
                        .until(SHOULD_STOP_SHOOTING.and(OperatorConstants.LOAD_NOW_TRIGGER.negate())),
                () -> isReadyForShooting(isDelivery) || OperatorConstants.LOAD_NOW_TRIGGER.getAsBoolean()
        ).repeatedly();
    }

    private static Command getLoadForShootingCommand(BooleanSupplier isDelivery) {
        return GeneralCommands.getContinuousConditionalCommand(
                new ParallelCommandGroup(
                        IndexerCommands.getSetTargetStateCommand(IndexerConstants.IndexerState.LOAD_FOR_DELIVERY),
                        LoaderCommands.getSetTargetStateCommand(LoaderConstants.LoaderState.LOAD_FOR_DELIVERY)
                ),
                new ParallelCommandGroup(
                        IndexerCommands.getSetTargetStateCommand(IndexerConstants.IndexerState.LOAD_FOR_SHOOTING),
                        LoaderCommands.getSetTargetStateCommand(LoaderConstants.LoaderState.LOAD_FOR_SHOOTING)
                ),
                isDelivery
        ).beforeStarting(ShooterCommands.getStartBoostTimerCommand());
    }

    private static Command getLoadForFixedShootingCommand(boolean isDelivery) {
        return new ConditionalCommand(
                new ParallelCommandGroup(
                        IndexerCommands.getSetTargetStateCommand(IndexerConstants.IndexerState.LOAD_FOR_DELIVERY),
//                        LoaderCommands.getAimForShootingCommand(() -> ShooterConstants.FIXED_DELIVERY_SHOOTING_SHOOTER_VELOCITY_METERS_PER_SECOND)
                        LoaderCommands.getSetTargetStateCommand(LoaderConstants.LoaderState.LOAD_FOR_DELIVERY)
                ),
                new ParallelCommandGroup(
                        IndexerCommands.getSetTargetStateCommand(IndexerConstants.IndexerState.LOAD_FOR_SHOOTING),
//                        LoaderCommands.getAimForShootingCommand(() -> TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetShootingVelocityMetersPerSecond)
                        LoaderCommands.getSetTargetStateCommand(LoaderConstants.LoaderState.LOAD_FOR_SHOOTING)
                ),
                () -> isDelivery
        ).beforeStarting(ShooterCommands.getStartBoostTimerCommand());
    }

    private static Command getAimHoodForFixedShootingCommand(Supplier<Rotation2d> targetAngleSupplier) {
        return GeneralCommands.getContinuousConditionalCommand(
                HoodCommands.getRestCommand(),
                HoodCommands.getSetTargetAngleCommand(targetAngleSupplier),
                OperatorConstants.LOWER_HOOD_TRIGGER
        );
    }

    private static Command getUpdateShootingCalculationsCommand() {
        return new RunCommand(ShootingCommands::updateShootingCalculations);
    }

    private static Command getAimSwerveWithOverrideCommand(Supplier<Rotation2d> rotationSupplier) {
        return GeneralCommands.getContinuousConditionalCommand(
                GeneralCommands.getFieldRelativeDriveCommand(),
                getAimSwerveCommand(rotationSupplier),
                SHOULD_OVERRIDE_SWERVE_AIM
        );
    }

    private static Command getAimFixedSwerveWithOverrideCommand(Supplier<Rotation2d> rotationSupplier) {
        return GeneralCommands.getContinuousConditionalCommand(
                GeneralCommands.getFieldRelativeDriveCommand(),
                getAimSwerveCommand(rotationSupplier),
                () -> SHOULD_OVERRIDE_FIXED_SHOOTING_SWERVE_AIM.getAsBoolean()
        );
    }

    private static Command getAimSwerveCommand(Supplier<Rotation2d> rotationSupplier) {
        return SwerveCommands.getClosedLoopFieldRelativeDriveCommand(
                () -> CommandConstants.calculateDriveStickAxisValue(OperatorConstants.DRIVER_CONTROLLER.getLeftY()),
                () -> CommandConstants.calculateDriveStickAxisValue(OperatorConstants.DRIVER_CONTROLLER.getLeftX()),
                () -> new FlippableRotation2d(rotationSupplier.get(), false)
        );
    }

    private static Command getAimHoodForShootingCommand() {
        return GeneralCommands.getContinuousConditionalCommand(
                HoodCommands.getRestCommand(),
                HoodCommands.getAimForShootingCommand(),
                () -> TrenchDetection.isHoodInTrenchZone() || OperatorConstants.LOWER_HOOD_TRIGGER.getAsBoolean()
        );
    }

    static Command getAimHoodWhenHopperReadyCommand(Supplier<Command> hoodAimCommand) {
        return new SequentialCommandGroup(
                getWaitUntilSafeForHoodToAimCommand(),
                hoodAimCommand.get()
        );
    }

    private static Command getWaitUntilSafeForHoodToAimCommand() {
        return new WaitUntilCommand(
                () -> RobotContainer.HOPPER.atState(HopperConstants.HopperState.OPEN)
        );
    }

    private static Command getSetTargetShootingLocationCommand() {
        return new RunCommand(() -> {
            final ShootingCalculations.TargetShootingLocation target = getTargetLocation();
            if (target != SHOOTING_CALCULATIONS.getCurrentTargetShootingLocation())
                SHOOTING_CALCULATIONS.setTargetShootingLocation(target);
        });
    }

    private static boolean isReadyForFixedDelivery() {
        final boolean isPitchReady = RobotContainer.HOOD.atAngle(HoodConstants.FIXED_DELIVERY_SHOOTING_HOOD_PITCH);
        final boolean isShooterVelocityReady = RobotContainer.SHOOTER.atVelocity(ShooterConstants.FIXED_DELIVERY_SHOOTING_SHOOTER_VELOCITY_METERS_PER_SECOND);
        final boolean isAngleReady = isSwerveAtAngle(SwerveConstants.FIXED_DELIVERY_TARGET_FIELD_RELATIVE_YAW);

        return isPitchReady && isShooterVelocityReady && isAngleReady;
    }

    private static boolean isReadyForFixedShootingAtHub() {
        final boolean isPitchReady = RobotContainer.HOOD.atAngle(TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetPitch);
        final boolean isShooterVelocityReady = RobotContainer.SHOOTER.atVelocity(TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetShootingVelocityMetersPerSecond);
        final boolean isAngleReady = isSwerveAtFixedAngle(TARGET_FIXED_SHOOTING_AT_HUB_STATE.targetFieldRelativeYaw);

        return isPitchReady && isShooterVelocityReady && isAngleReady;
    }

    private static boolean isSwerveAtFixedAngle(FlippableRotation2d targetFieldRelativeYaw) {
        if (SHOULD_OVERRIDE_FIXED_SHOOTING_SWERVE_AIM != null && SHOULD_OVERRIDE_FIXED_SHOOTING_SWERVE_AIM.getAsBoolean())
            return true;

        return RobotContainer.SWERVE.atAngle(targetFieldRelativeYaw);
    }

    private static boolean isSwerveAtAngle(FlippableRotation2d targetFieldRelativeYaw) {
        if (SHOULD_OVERRIDE_SWERVE_AIM != null && SHOULD_OVERRIDE_SWERVE_AIM.getAsBoolean())
            return true;

        return RobotContainer.SWERVE.atAngle(targetFieldRelativeYaw);
    }

    private static void updateShootingCalculations() {
        SHOOTING_CALCULATIONS.updateCalculations();
    }

    private static ShootingCalculations.TargetShootingLocation getTargetLocation() {
        if (FieldConstants.isRobotInAllianceZone())
            return ShootingCalculations.TargetShootingLocation.HUB;

        if (FieldConstants.isRight())
            return ShootingCalculations.TargetShootingLocation.RIGHT_DELIVERY_LOCATION;

        return ShootingCalculations.TargetShootingLocation.LEFT_DELIVERY_LOCATION;
    }

    private static FixedShootingPosition getClosestTrench() {
        return FieldConstants.isRight() ? FixedShootingPosition.RIGHT_TRENCH : FixedShootingPosition.LEFT_TRENCH;
    }

    private static FixedShootingPosition getClosestSideOfTower() {
        final Translation2d robotPosition = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getTranslation();
        final Translation2d rightOfTowerPosition = FieldConstants.RIGHT_OF_TOWER_POSITION.get();
        final Translation2d leftOfTowerPosition = FieldConstants.LEFT_OF_TOWER_POSITION.get();

        final double distanceToRight = robotPosition.getDistance(rightOfTowerPosition);
        final double distanceToLeft = robotPosition.getDistance(leftOfTowerPosition);

        return distanceToRight <= distanceToLeft ? FixedShootingPosition.RIGHT_OF_TOWER : FixedShootingPosition.LEFT_OF_TOWER;
    }

    private static void setTargetFixedShootingAtHubState(FixedShootingPosition targetFixedShootingAtHubState) {
        TARGET_FIXED_SHOOTING_AT_HUB_STATE = targetFixedShootingAtHubState;
    }

    private static boolean isReadyForShooting(BooleanSupplier isDelivery) {
        if (!isReadyToShootWithSwerveOverride())
            return false;

        if (isDelivery.getAsBoolean())
            return !isDeliveryHittingHub();

        return MatchTracker.isHubActive();
    }

    private static boolean isReadyToShootWithSwerveOverride() {
        final ShootingState targetShootingState = SHOOTING_CALCULATIONS.getTargetShootingState();
        final boolean isYawReady = isSwerveAtAngle(new FlippableRotation2d(targetShootingState.targetFieldRelativeYaw(), false));
        final boolean isPitchReady = RobotContainer.HOOD.atTargetAngle();
        final boolean isShooterVelocityReady = RobotContainer.SHOOTER.atTargetVelocity();

        Logger.recordOutput("ShootingCalculations/Conditions/isShooterReady", isShooterVelocityReady);
        Logger.recordOutput("ShootingCalculations/Conditions/isHoodReady", isPitchReady);
        Logger.recordOutput("ShootingCalculations/Conditions/isSwerveReady", isYawReady);

        return isYawReady && isPitchReady && isShooterVelocityReady;
    }

    private static boolean isDeliveryHittingHub() {
        final ShootingCalculations.TargetShootingLocation currentTarget = SHOOTING_CALCULATIONS.getCurrentTargetShootingLocation();

        if (!currentTarget.isDelivery)
            return false;

        return isDeliveryHittingHub(currentTarget);
    }

    private static boolean isDeliveryHittingHub(ShootingCalculations.TargetShootingLocation targetLocation) {
        final Translation2d robotPosition = RobotContainer.ROBOT_POSE_ESTIMATOR.getEstimatedRobotPose().getTranslation();
        final Translation2d deliveryPosition = getDeliveryPosition(targetLocation);

        final Translation2d hubPosition = FieldConstants.HUB_POSITION.get();
        final Translation2d oppositesHubPosition = getFlippedHubPosition();

        final boolean isHittingRegularHub = doesDeliveryHitHub(robotPosition, deliveryPosition, hubPosition);
        final boolean isHittingOppositeHub = doesDeliveryHitHub(robotPosition, deliveryPosition, oppositesHubPosition);
        final boolean isHittingHub = isHittingRegularHub || isHittingOppositeHub;

        Logger.recordOutput("Shooting/Delivery/HittingHub/IsHittingHub", isHittingHub);
        Logger.recordOutput("Shooting/Delivery/HittingHub/TargetLocation", targetLocation.name());

        return isHittingHub;
    }

    private static Translation2d getFlippedHubPosition() {
        final Translation2d hubPosition = FieldConstants.HUB_POSITION.get();

        return new Translation2d(
                FieldConstants.FIELD_LENGTH_METERS - hubPosition.getX(),
                FieldConstants.FIELD_WIDTH_METERS - hubPosition.getY()
        );
    }

    private static boolean doesDeliveryHitHub(Translation2d robotPosition, Translation2d deliveryPosition, Translation2d hubPosition) {
        final double minimumX = hubPosition.getX() - FieldConstants.HALF_SIZE_OF_HUB_CENTER_X;
        final double maximumX = hubPosition.getX() + FieldConstants.HALF_SIZE_OF_HUB_CENTER_X;
        final double minimumY = hubPosition.getY() - FieldConstants.HALF_SIZE_OF_HUB_CENTER_X - FieldConstants.EXTRA_HUB_WIDTH;
        final double maximumY = hubPosition.getY() + FieldConstants.HALF_SIZE_OF_HUB_CENTER_X + FieldConstants.EXTRA_HUB_WIDTH;

        return doesDeliveryShootingLineIntersectHub(
                robotPosition,
                deliveryPosition,
                minimumX,
                maximumX,
                minimumY,
                maximumY
        );
    }

    private static Translation2d getDeliveryPosition(ShootingCalculations.TargetShootingLocation targetLocation) {
        if (targetLocation == ShootingCalculations.TargetShootingLocation.RIGHT_DELIVERY_LOCATION)
            return FieldConstants.RIGHT_DELIVERY_POSITION.get();

        return FieldConstants.LEFT_DELIVERY_POSITION.get();
    }

    private static boolean doesDeliveryShootingLineIntersectHub(
            Translation2d deliveryPathStart,
            Translation2d deliveryPathEnd,
            double hubRectangleMinimumX,
            double hubRectangleMaximumX,
            double hubRectangleMinimumY,
            double hubRectangleMaximumY
    ) {
        final Translation2d bottomLeftHubCorner = new Translation2d(hubRectangleMinimumX, hubRectangleMinimumY);
        final Translation2d bottomRightHubCorner = new Translation2d(hubRectangleMaximumX, hubRectangleMinimumY);
        final Translation2d topLeftHubCorner = new Translation2d(hubRectangleMinimumX, hubRectangleMaximumY);
        final Translation2d topRightHubCorner = new Translation2d(hubRectangleMaximumX, hubRectangleMaximumY);

        return doLinesIntersect(deliveryPathStart, deliveryPathEnd, bottomLeftHubCorner, bottomRightHubCorner) ||
                doLinesIntersect(deliveryPathStart, deliveryPathEnd, bottomRightHubCorner, topRightHubCorner) ||
                doLinesIntersect(deliveryPathStart, deliveryPathEnd, topRightHubCorner, topLeftHubCorner) ||
                doLinesIntersect(deliveryPathStart, deliveryPathEnd, topLeftHubCorner, bottomLeftHubCorner);
    }

    private static boolean doLinesIntersect(
            Translation2d deliveryPathStartPoint,
            Translation2d deliveryPathEndPoint,
            Translation2d hubSideStartPoint,
            Translation2d hubSideEndPoint
    ) {
        final double firstDeltaX = deliveryPathEndPoint.getX() - deliveryPathStartPoint.getX();
        final double firstDeltaY = deliveryPathEndPoint.getY() - deliveryPathStartPoint.getY();
        final double secondDeltaX = hubSideEndPoint.getX() - hubSideStartPoint.getX();
        final double secondDeltaY = hubSideEndPoint.getY() - hubSideStartPoint.getY();

        final double denominator = (-secondDeltaX * firstDeltaY + firstDeltaX * secondDeltaY);

        if (denominator == 0)
            return false;

        final double firstIntersection =
                (-firstDeltaY * (deliveryPathStartPoint.getX() - hubSideStartPoint.getX()) + firstDeltaX * (deliveryPathStartPoint.getY() - hubSideStartPoint.getY())) / denominator;
        final double secondIntersection =
                (secondDeltaX * (deliveryPathStartPoint.getY() - hubSideStartPoint.getY()) - secondDeltaY * (deliveryPathStartPoint.getX() - hubSideStartPoint.getX())) / denominator;

        return firstIntersection >= 0 && firstIntersection <= 1 && secondIntersection >= 0 && secondIntersection <= 1;
    }

    public static void enableOverrideGameData() {
        SHOULD_OVERRIDE_GAME_DATA.set(true);
    }

    public static void disableOverrideGameData() {
        SHOULD_OVERRIDE_GAME_DATA.set(false);
    }

    public static void enableOverrideSwerveAim() {
        SHOULD_OVERRIDE_FIXED_SHOOTING_SWERVE_AIM.set(true);
    }

    public static void disableOverrideSwerveAim() {
        SHOULD_OVERRIDE_FIXED_SHOOTING_SWERVE_AIM.set(false);
    }

    public enum FixedShootingPosition { // TODO: Get all values from shooting calculations IRL
        IN_FRONT_OF_TOWER(Rotation2d.fromDegrees(20), 7.7, Rotation2d.fromDegrees(6.6), new Translation2d(14.8, 4.35), 1.05),
        BETWEEN_TOWER_AND_HUB(Rotation2d.fromDegrees(20), 6.68, Rotation2d.fromDegrees(0), new Translation2d(14, 4), 1.05),
        RIGHT_TRENCH(Rotation2d.fromDegrees(20), 7.85, Rotation2d.fromDegrees(78), new Translation2d(12.6, 7.4), 1.13),
        LEFT_TRENCH(Rotation2d.fromDegrees(20), 7.85, Rotation2d.fromDegrees(-78), new Translation2d(12.6, 0), 1.13),
        RIGHT_OF_TOWER(Rotation2d.fromDegrees(30), 8.1, Rotation2d.fromDegrees(23), new Translation2d(15.5, 5.5), 1.16),
        LEFT_OF_TOWER(Rotation2d.fromDegrees(30), 8.1, Rotation2d.fromDegrees(-23), new Translation2d(15.5, 3), 1.16),
        BACK_RIGHT(Rotation2d.fromDegrees(40), 8.7, Rotation2d.fromDegrees(41), new Translation2d(15.7, 7.4), 1.2),
        BACK_LEFT(Rotation2d.fromDegrees(40), 8.7, Rotation2d.fromDegrees(-41), new Translation2d(15.7, 0), 1.2),
        AUTONOMOUS_DOUBLE_SWIPE_LEFT(Rotation2d.fromDegrees(24), 7.8, Rotation2d.fromDegrees(-59), new Translation2d(13.59, 1.198), 1.1),
        AUTONOMOUS_DOUBLE_SWIPE_RIGHT(Rotation2d.fromDegrees(24), 7.8, Rotation2d.fromDegrees(59), new Translation2d(13.59, 6.88), 1.1),
        AUTONOMOUS_BASIC_LEFT(Rotation2d.fromDegrees(20), 6.74, Rotation2d.fromDegrees(0), new Translation2d(14.3, 4), 1.05),
        AUTONOMOUS_BASIC_RIGHT(Rotation2d.fromDegrees(20), 6.74, Rotation2d.fromDegrees(0), new Translation2d(14.3, 4), 1.05);

        private final Rotation2d targetPitch;
        private final double targetShootingVelocityMetersPerSecond;
        private final double targetBoostMultiplier;
        private final FlippableRotation2d targetFieldRelativeYaw;
        private final FlippableTranslation2d resetPose;

        FixedShootingPosition(Rotation2d targetPitch, double targetShootingVelocityMetersPerSecond, Rotation2d targetFieldRelativeYaw, Translation2d position, double targetBoostMultiplier) {
            this.targetPitch = targetPitch;
            this.targetShootingVelocityMetersPerSecond = targetShootingVelocityMetersPerSecond;
            this.targetBoostMultiplier = targetBoostMultiplier;
            this.targetFieldRelativeYaw = new FlippableRotation2d(targetFieldRelativeYaw, true);
            this.resetPose = new FlippableTranslation2d(position, true);
        }
    }
}