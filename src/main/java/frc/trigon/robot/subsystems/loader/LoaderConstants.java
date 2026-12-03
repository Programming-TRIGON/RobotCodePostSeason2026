package frc.trigon.robot.subsystems.loader;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.trigon.lib.hardware.RobotHardwareStats;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXMotor;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXSignal;
import frc.trigon.lib.hardware.simulation.SimpleMotorSimulation;
import frc.trigon.lib.utilities.mechanisms.SpeedMechanism2d;

public class LoaderConstants {
    private static final int
            MASTER_MOTOR_ID = 15,
            FOLLOWER_MOTOR_ID = 16;
    private static final String
            MASTER_MOTOR_NAME = "LoaderMasterMotor",
            FOLLOWER_MOTOR_NAME = "LoaderFollowerMotor";

    static final TalonFXMotor
            MASTER_MOTOR = new TalonFXMotor(MASTER_MOTOR_ID, MASTER_MOTOR_NAME),
            FOLLOWER_MOTOR = new TalonFXMotor(FOLLOWER_MOTOR_ID, FOLLOWER_MOTOR_NAME);

    static final boolean FOC_ENABLED = true;
    private static final double GEAR_RATIO = 29.0 / 18;
    private static final MotorAlignmentValue FOLLOWER_ALIGNMENT_TO_MASTER = MotorAlignmentValue.Opposed;

    private static final int MOTOR_AMOUNT = 2;
    private static final DCMotor GEARBOX = DCMotor.getKrakenX60Foc(MOTOR_AMOUNT);
    private static final double MOMENT_OF_INERTIA = 0.003;
    static final SimpleMotorSimulation SIMULATION = new SimpleMotorSimulation(
            GEARBOX,
            GEAR_RATIO,
            MOMENT_OF_INERTIA
    );

    static final SysIdRoutine.Config SYSID_CONFIG = new SysIdRoutine.Config(
            Units.Volts.of(1).per(Units.Second),
            Units.Volts.of(3),
            null
    );

    private static final double MAXIMUM_DISPLAYABLE_VELOCITY = 15;
    private static final String LOADER_MECHANISM_NAME = "LoaderMechanism";
    static final SpeedMechanism2d LOADER_MECHANISM = new SpeedMechanism2d(
            LOADER_MECHANISM_NAME,
            MAXIMUM_DISPLAYABLE_VELOCITY
    );

    static final double MAXIMUM_LOADER_VELOCITY_METERS_PER_SECOND = 10;
    public static final double LOAD_FOR_SHOOTING_VELOCITY_THRESHOLD = 1;
    public static final double EJECT_FROM_INTAKE_VELOCITY_THRESHOLD = -1;
    static final double WHEEL_DIAMETER_METERS = 0.05;
    static final double VELOCITY_TOLERANCE_METERS_PER_SECOND = 0.2;
    public static final double TARGET_PERCENTAGE_OF_SHOOTER_VELOCITY = 0.67;

    static {
        configureLoaderMasterMotor();
        configureLoaderFollowerMotor();
    }

    private static void configureLoaderMasterMotor() {
        final TalonFXConfiguration config = new TalonFXConfiguration();

        config.Audio.BeepOnBoot = false;
        config.Audio.BeepOnConfig = false;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.Feedback.SensorToMechanismRatio = GEAR_RATIO;

        config.Slot0.kP = RobotHardwareStats.isSimulation() ? 0.024919 : 0.025472;
        config.Slot0.kI = RobotHardwareStats.isSimulation() ? 0 : 0;
        config.Slot0.kD = RobotHardwareStats.isSimulation() ? 0 : 0;
        config.Slot0.kS = RobotHardwareStats.isSimulation() ? 0.0082118 : 0.3529;
        config.Slot0.kV = RobotHardwareStats.isSimulation() ? 0.34824 : 0.3529;
        config.Slot0.kA = RobotHardwareStats.isSimulation() ? 0.0080956 : 0.0078458;

        config.MotionMagic.MotionMagicCruiseVelocity = RobotHardwareStats.isSimulation() ? 15 : Loader.metersToRotations(10);
        config.MotionMagic.MotionMagicAcceleration = RobotHardwareStats.isSimulation() ? 60 : Loader.metersToRotations(30);
        config.MotionMagic.MotionMagicJerk = config.MotionMagic.MotionMagicAcceleration * 10;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 50;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 35;

        MASTER_MOTOR.applyConfiguration(config);
        MASTER_MOTOR.setPhysicsSimulation(SIMULATION);

        MASTER_MOTOR.registerSignal(TalonFXSignal.STATOR_CURRENT, 100);
        MASTER_MOTOR.registerSignal(TalonFXSignal.MOTOR_VOLTAGE, 100);
        MASTER_MOTOR.registerSignal(TalonFXSignal.VELOCITY, 100);
        MASTER_MOTOR.registerSignal(TalonFXSignal.POSITION, 100);
        MASTER_MOTOR.registerSignal(TalonFXSignal.CLOSED_LOOP_REFERENCE, 100);
    }

    private static void configureLoaderFollowerMotor() {
        final TalonFXConfiguration config = new TalonFXConfiguration();

        config.Audio.BeepOnBoot = false;
        config.Audio.BeepOnConfig = false;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.Feedback.SensorToMechanismRatio = GEAR_RATIO;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 50;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 35;

        FOLLOWER_MOTOR.applyConfiguration(config);
        FOLLOWER_MOTOR.setPhysicsSimulation(SIMULATION);

        final Follower followRequest = new Follower(MASTER_MOTOR.getID(), FOLLOWER_ALIGNMENT_TO_MASTER);
        FOLLOWER_MOTOR.setControl(followRequest);

        FOLLOWER_MOTOR.registerSignal(TalonFXSignal.STATOR_CURRENT, 100);
        FOLLOWER_MOTOR.registerSignal(TalonFXSignal.MOTOR_VOLTAGE, 100);
        FOLLOWER_MOTOR.registerSignal(TalonFXSignal.VELOCITY, 100);
        FOLLOWER_MOTOR.registerSignal(TalonFXSignal.POSITION, 100);
        FOLLOWER_MOTOR.registerSignal(TalonFXSignal.CLOSED_LOOP_REFERENCE, 100);
    }

    public enum LoaderState {
        LOAD_FOR_DELIVERY(5),
        LOAD_FOR_SHOOTING(5),
        PRELOAD(1),
        EJECT_FROM_INTAKE(-4),
        EJECT_FROM_SHOOTER(4),
        REST(0);

        public final double targetVelocityMetersPerSecond;

        LoaderState(double targetVelocityMetersPerSecond) {
            this.targetVelocityMetersPerSecond = targetVelocityMetersPerSecond;
        }
    }
}