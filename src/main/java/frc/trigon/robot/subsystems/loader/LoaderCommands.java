package frc.trigon.robot.subsystems.loader;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import frc.trigon.lib.commands.ExecuteEndCommand;
import frc.trigon.lib.commands.NetworkTablesCommand;
import frc.trigon.robot.RobotContainer;

import java.awt.*;
import java.util.Set;
import java.util.function.DoubleSupplier;

public class LoaderCommands {
    public static Command getDebuggingCommand() {
        return new NetworkTablesCommand(
                RobotContainer.LOADER::setTargetVelocity,
                false,
                Set.of(RobotContainer.LOADER),
                "Debugging/LoaderTargetVelocityMetersPerSecond"
        );
    }

    public static Command getSetTargetStateCommand(LoaderConstants.LoaderState targetState) {
        return new StartEndCommand(
                () -> RobotContainer.LOADER.setTargetState(targetState),
                RobotContainer.LOADER::stop,
                RobotContainer.LOADER
        );
    }

    public static Command getLoaderPreloadCommand() {
        return new StartEndCommand(
                ()-> RobotContainer.LOADER.setTargetState(LoaderConstants.LoaderState.PRELOAD),
                RobotContainer.LOADER::stop,
                RobotContainer.LOADER
        );
    }

    public static Command getSetTargetVelocityCommand(DoubleSupplier targetVelocityMetersPerSecond) {
        return new ExecuteEndCommand(
                () -> RobotContainer.LOADER.setTargetVelocity(targetVelocityMetersPerSecond.getAsDouble()),
                RobotContainer.LOADER::stop,
                RobotContainer.LOADER
        );
    }

    public static Command getAimForShootingCommand(DoubleSupplier shooterTargetVelocityMetersPerSecond) {
        return new ExecuteEndCommand(
                () -> RobotContainer.LOADER.aimForShooting(shooterTargetVelocityMetersPerSecond.getAsDouble()),
                RobotContainer.LOADER::stop,
                RobotContainer.LOADER
        );
    }

    public static Command getStopCommand() {
        return new StartEndCommand(
                RobotContainer.LOADER::stop,
                () -> {
                },
                RobotContainer.LOADER
        );
    }
}