package frc.trigon.robot.subsystems.shooter;

import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXMotor;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXSignal;
import frc.trigon.lib.utilities.Conversions;
import frc.trigon.robot.misc.shootingcalculations.ShootingCalculations;
import frc.trigon.robot.misc.shootingcalculations.ShootingState;
import frc.trigon.robot.subsystems.MotorSubsystem;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Shooter extends MotorSubsystem {
    private final ShootingCalculations shootingCalculations = ShootingCalculations.getInstance();
    private final TalonFXMotor motor = ShooterConstants.MASTER_MOTOR;
    private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(ShooterConstants.FOC_ENABLED);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0).withEnableFOC(ShooterConstants.FOC_ENABLED);
    private final Timer boostTimer = new Timer();
    private double targetVelocityMetersPerSecond = 0;
    private double targetBoostMultiplier = ShooterConstants.DEFAULT_BOOST_MULTIPLIER;
    private boolean isBoostEnabled = false;

    public Shooter() {
        setName("Shooter");
    }

    @Override
    public void updateLog(SysIdRoutineLog log) {
        log.motor("ShooterMasterMotor")
                .angularPosition(Units.Rotations.of(motor.getSignal(TalonFXSignal.POSITION)))
                .angularVelocity(Units.RotationsPerSecond.of(getCurrentVelocityRotationPerSecond()))
                .voltage(Units.Volts.of(motor.getSignal(TalonFXSignal.MOTOR_VOLTAGE)));
    }

    @Override
    public void stop() {
        disableBoost();
        motor.stopMotor();
        targetVelocityMetersPerSecond = 0;
        ShooterConstants.MECHANISM.setTargetVelocity(0);
    }

    @Override
    public void updatePeriodically() {
        motor.update();
        ShooterConstants.FOLLOWER_MOTOR.update();
        updateBoost();
        final double currentVelocityMetersPerSecond = getCurrentVelocityMetersPerSecond();
        final double targetProfiledVelocityMetersPerSecond = rotationToMeters(motor.getSignal(TalonFXSignal.CLOSED_LOOP_REFERENCE));
        Logger.recordOutput("Shooter/CurrentVelocityMetersPerSecond", currentVelocityMetersPerSecond);
        Logger.recordOutput("Shooter/TargetVelocityMetersPerSecond", getBoostedTargetVelocityMetersPerSecond());
        Logger.recordOutput("Shooter/TargetProfiledVelocityMetersPerSecond", targetProfiledVelocityMetersPerSecond);
        Logger.recordOutput("Shooter/IsBoostEnabled", isBoostEnabled);
        Logger.recordOutput("Shooter/TargetBoostMultiplier", targetBoostMultiplier);
    }

    @Override
    public void sysIDDrive(double targetVoltage) {
        motor.setControl(voltageRequest.withOutput(targetVoltage));
    }

    @Override
    public SysIdRoutine.Config getSysIDConfig() {
        return ShooterConstants.SYSID_CONFIG;
    }

    @Override
    public void updateMechanism() {
        final double currentVelocityMetersPerSecond = getCurrentVelocityMetersPerSecond();
        final double targetProfiledVelocityMetersPerSecond = rotationToMeters(motor.getSignal(TalonFXSignal.CLOSED_LOOP_REFERENCE));
        ShooterConstants.MECHANISM.update(
                currentVelocityMetersPerSecond,
                targetProfiledVelocityMetersPerSecond
        );
    }

    @AutoLogOutput(key = "Shooter/AtTargetVelocity")
    public boolean atTargetVelocity() {
        return atVelocity(targetVelocityMetersPerSecond);
    }

    public boolean atVelocity(double targetVelocityMetersPerSecond) {
        if (isBoostEnabled)
            return getCurrentVelocityMetersPerSecond() > targetVelocityMetersPerSecond - ShooterConstants.VELOCITY_TOLERANCE_METERS_PER_SECOND;
        return Math.abs(getCurrentVelocityMetersPerSecond() - targetVelocityMetersPerSecond) < ShooterConstants.VELOCITY_TOLERANCE_METERS_PER_SECOND;
    }

    public double getCurrentVelocityMetersPerSecond() {
        return rotationToMeters(getCurrentVelocityRotationPerSecond());
    }

    public double getCurrentVelocityRotationPerSecond() {
        return motor.getSignal(TalonFXSignal.VELOCITY);
    }

    public double getTargetVelocityMetersPerSecond() {
        return targetVelocityMetersPerSecond;
    }

    void aimForShooting() {
        final ShootingState targetShootingState = shootingCalculations.getTargetShootingState();
        setTargetVelocity(targetShootingState.targetShootingVelocityMetersPerSecond(), targetShootingState.targetBoostMultiplier());
    }

    void setTargetVelocity(double targetVelocityMetersPerSecond) {
        setTargetVelocity(targetVelocityMetersPerSecond, ShooterConstants.DEFAULT_BOOST_MULTIPLIER);
    }

    void setTargetVelocity(double targetVelocityMetersPerSecond, double targetBoostMultiplier) {
        this.targetVelocityMetersPerSecond = targetVelocityMetersPerSecond;
        this.targetBoostMultiplier = targetBoostMultiplier;
        applyTargetVelocity();
    }

    void enableBoost() {
        isBoostEnabled = true;
        boostTimer.stop();
        boostTimer.reset();
    }

    void startBoostTimer() {
        if (isBoostEnabled && !boostTimer.isRunning())
            boostTimer.restart();
    }

    private void updateBoost() {
        if (!isBoostEnabled || !boostTimer.hasElapsed(ShooterConstants.BOOST_DURATION_SECONDS))
            return;

        disableBoost();
        applyTargetVelocity();
    }

    private void disableBoost() {
        isBoostEnabled = false;
        boostTimer.stop();
        boostTimer.reset();
    }

    private void applyTargetVelocity() {
        motor.setControl(velocityRequest.withVelocity(meterToRotations(getBoostedTargetVelocityMetersPerSecond())));
    }

    private double getBoostedTargetVelocityMetersPerSecond() {
        return isBoostEnabled ? targetVelocityMetersPerSecond * targetBoostMultiplier : targetVelocityMetersPerSecond;
    }

    private double meterToRotations(double distanceMeters) {
        return Conversions.distanceToRotations(distanceMeters, ShooterConstants.EFFECTIVE_WHEEL_DIAMETER);
    }

    private double rotationToMeters(double rotation) {
        return Conversions.rotationsToDistance(rotation, ShooterConstants.EFFECTIVE_WHEEL_DIAMETER);
    }
}