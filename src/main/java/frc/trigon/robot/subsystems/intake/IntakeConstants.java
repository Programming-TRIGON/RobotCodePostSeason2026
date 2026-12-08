package frc.trigon.robot.subsystems.intake;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.*;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.event.BooleanEvent;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.trigon.lib.hardware.RobotHardwareStats;
import frc.trigon.lib.hardware.phoenix6.cancoder.CANcoderEncoder;
import frc.trigon.lib.hardware.phoenix6.cancoder.CANcoderSignal;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXMotor;
import frc.trigon.lib.hardware.phoenix6.talonfx.TalonFXSignal;
import frc.trigon.lib.hardware.simulation.SimpleMotorSimulation;
import frc.trigon.lib.hardware.simulation.SingleJointedArmSimulation;
import frc.trigon.lib.utilities.mechanisms.SingleJointedArmMechanism2d;
import frc.trigon.lib.utilities.mechanisms.SpeedMechanism2d;
import frc.trigon.robot.RobotContainer;
import frc.trigon.robot.constants.RobotConstants;

public class IntakeConstants {
    private static final int
            MASTER_INTAKE_MOTOR_ID = 10,
            FOLLOWER_INTAKE_MOTOR_ID = 11,
            MASTER_ANGLE_MOTOR_ID = 12,
            FOLLOWER_ANGLE_MOTOR_ID = 13,
            ANGLE_ENCODER_ID = 11;
    private static final String
            MASTER_INTAKE_MOTOR_NAME = "IntakeMasterMotor",
            FOLLOWER_INTAKE_MOTOR_NAME = "IntakeFollowerMotor",
            MASTER_ANGLE_MOTOR_NAME = "IntakeMasterAngleMotor",
            FOLLOWER_ANGLE_MOTOR_NAME = "IntakeFollowerAngleMotor",
            ANGLE_ENCODER_NAME = "IntakeAngleEncoder";
    static final TalonFXMotor
            MASTER_INTAKE_MOTOR = new TalonFXMotor(MASTER_INTAKE_MOTOR_ID, MASTER_INTAKE_MOTOR_NAME, RobotConstants.CANIVORE_NAME),
            FOLLOWER_INTAKE_MOTOR = new TalonFXMotor(FOLLOWER_INTAKE_MOTOR_ID, FOLLOWER_INTAKE_MOTOR_NAME, RobotConstants.CANIVORE_NAME),
            MASTER_ANGLE_MOTOR = new TalonFXMotor(MASTER_ANGLE_MOTOR_ID, MASTER_ANGLE_MOTOR_NAME, RobotConstants.CANIVORE_NAME),
            FOLLOWER_ANGLE_MOTOR = new TalonFXMotor(FOLLOWER_ANGLE_MOTOR_ID, FOLLOWER_ANGLE_MOTOR_NAME, RobotConstants.CANIVORE_NAME);
    static final CANcoderEncoder ANGLE_ENCODER = new CANcoderEncoder(ANGLE_ENCODER_ID, ANGLE_ENCODER_NAME, RobotConstants.CANIVORE_NAME);

    private static final double
            ARM_SENSOR_TO_MECHANISM_GEAR_RATIO = 1,
            ARM_ROTOR_TO_SENSOR_GEAR_RATIO = 72.62,
            INTAKE_MOTOR_GEAR_RATIO = 2.55;
    static final boolean FOC_ENABLED = true;
    private static final MotorAlignmentValue
            INTAKE_MOTORS_FOLLOWER_ALIGNMENT_TO_MASTER = MotorAlignmentValue.Opposed,
            ANGLE_MOTORS_FOLLOWER_ALIGNMENT_TO_MASTER = MotorAlignmentValue.Opposed;
    private static final double
            INTAKE_MOTORS_STATOR_CURRENT_LIMIT = 75,
            INTAKE_MOTORS_SUPPLY_CURRENT_LIMIT = 35,
            ANGLE_MOTORS_CURRENT_LIMIT = 40;
    static final double
            DEFAULT_MAXIMUM_VELOCITY = RobotHardwareStats.isSimulation() ? 8 : 3,
            DEFAULT_MAXIMUM_ACCELERATION = RobotHardwareStats.isSimulation() ? 8 : 2;

    private static final int
            ANGLE_MOTOR_AMOUNT = 2,
            INTAKE_MOTOR_AMOUNT = 2;
    private static final DCMotor
            ANGLE_GEARBOX = DCMotor.getKrakenX44Foc(ANGLE_MOTOR_AMOUNT),
            INTAKE_GEARBOX = DCMotor.getKrakenX60Foc(INTAKE_MOTOR_AMOUNT);
    private static final double
            INTAKE_LENGTH_METERS = 0.369,
            INTAKE_MASS_KILOGRAMS = 3.2;
    static final Rotation2d
            MINIMUM_ANGLE = Rotation2d.fromDegrees(-16),
            MAXIMUM_ANGLE = Rotation2d.fromDegrees(110);
    private static final boolean SHOULD_ARM_SIMULATE_GRAVITY = true;
    private static final double INTAKE_MOTOR_MOMENT_OF_INERTIA = 0.003;
    static final SingleJointedArmSimulation INTAKE_ANGLE_SIMULATION = new SingleJointedArmSimulation(
            ANGLE_GEARBOX,
            ARM_ROTOR_TO_SENSOR_GEAR_RATIO * ARM_SENSOR_TO_MECHANISM_GEAR_RATIO,
            INTAKE_LENGTH_METERS,
            INTAKE_MASS_KILOGRAMS,
            MINIMUM_ANGLE,
            MAXIMUM_ANGLE,
            SHOULD_ARM_SIMULATE_GRAVITY
    );
    static final SimpleMotorSimulation INTAKE_SIMULATION = new SimpleMotorSimulation(
            INTAKE_GEARBOX,
            INTAKE_MOTOR_GEAR_RATIO,
            INTAKE_MOTOR_MOMENT_OF_INERTIA
    );

    static final SysIdRoutine.Config SYSID_CONFIG = new SysIdRoutine.Config(
            Units.Volts.of(0.5).per(Units.Seconds),
            Units.Volts.of(1),
            null
    );

    private static final String
            ANGLE_MOTOR_MECHANISM_NAME = "IntakeAngleMotorMechanism",
            INTAKE_MOTOR_MECHANISM_NAME = "IntakeMotorMechanism";
    private static final Color ANGLE_MOTOR_MECHANISM_COLOR = Color.kOrange;
    private static final double INTAKE_MOTOR_MAXIMUM_DISPLAYABLE_VOLTAGE = 12;
    static final SingleJointedArmMechanism2d INTAKE_ANGLE_MOTOR_MECHANISM = new SingleJointedArmMechanism2d(
            ANGLE_MOTOR_MECHANISM_NAME,
            INTAKE_LENGTH_METERS,
            ANGLE_MOTOR_MECHANISM_COLOR
    );
    static final SpeedMechanism2d INTAKE_MOTOR_MECHANISM = new SpeedMechanism2d(
            INTAKE_MOTOR_MECHANISM_NAME,
            INTAKE_MOTOR_MAXIMUM_DISPLAYABLE_VOLTAGE
    );
    static final Pose3d INTAKE_VISUALIZATION_ORIGIN_POINT = new Pose3d(
            new Translation3d(0.31, 0, 0.19105),
            new Rotation3d(0, 0, 0)
    );

    static final Rotation2d ANGLE_TOLERANCE = Rotation2d.fromDegrees(3);
    static final double INTAKE_ASSIST_CURRENT_THRESHOLD = 18;
    static final Rotation2d
            MINIMUM_ANGLE_FOR_HOPPER_START_CLOSING = Rotation2d.fromDegrees(90),
            MINIMUM_ANGLE_FOR_HOPPER_TO_AGITATE = Rotation2d.fromDegrees(32);//TODO: Find angle
    static final BooleanEvent IS_STUCK = new BooleanEvent(
            CommandScheduler.getInstance().getActiveButtonLoop(),
            () -> MASTER_ANGLE_MOTOR.getSignal(TalonFXSignal.STATOR_CURRENT) >= 30
    ).debounce(0.3);

    static {
        configureMasterAngleMotor();
        configureFollowerAngleMotor();
        configureMasterIntakeMotor();
        configureFollowerIntakeMotor();
        configureAngleEncoder();
    }

    private static void configureMasterAngleMotor() {
        final TalonFXConfiguration config = new TalonFXConfiguration();

        config.Audio.BeepOnBoot = false;
        config.Audio.BeepOnConfig = false;

        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        config.Feedback.FeedbackRemoteSensorID = ANGLE_ENCODER.getID();
        config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
        config.Feedback.RotorToSensorRatio = ARM_ROTOR_TO_SENSOR_GEAR_RATIO;
        config.Feedback.SensorToMechanismRatio = ARM_SENSOR_TO_MECHANISM_GEAR_RATIO;


        config.Slot0.kP = RobotHardwareStats.isSimulation() ? 70 : 26;
        config.Slot0.kI = RobotHardwareStats.isSimulation() ? 0 : 0.05;
        config.Slot0.kD = RobotHardwareStats.isSimulation() ? 0 : 3;
        config.Slot0.kS = RobotHardwareStats.isSimulation() ? 0.0012995 : 0.41046875;
        config.Slot0.kV = RobotHardwareStats.isSimulation() ? 4.2246 : 3.8;
        config.Slot0.kA = RobotHardwareStats.isSimulation() ? 0.13211 : 0;
        config.Slot0.kG = RobotHardwareStats.isSimulation() ? 0.15639 : 0.38;

        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        config.Slot0.GravityArmPositionOffset = -0.0400390625;
        config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseVelocitySign;

        config.MotionMagic.MotionMagicCruiseVelocity = DEFAULT_MAXIMUM_VELOCITY;
        config.MotionMagic.MotionMagicAcceleration = DEFAULT_MAXIMUM_ACCELERATION;
        config.MotionMagic.MotionMagicJerk = config.MotionMagic.MotionMagicAcceleration * 10;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = ANGLE_MOTORS_CURRENT_LIMIT;

        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAXIMUM_ANGLE.getRotations();
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MINIMUM_ANGLE.getRotations();

        MASTER_ANGLE_MOTOR.applyConfiguration(config);
        MASTER_ANGLE_MOTOR.setPhysicsSimulation(INTAKE_ANGLE_SIMULATION);

        MASTER_ANGLE_MOTOR.registerSignal(TalonFXSignal.VELOCITY, 50);
        MASTER_ANGLE_MOTOR.registerSignal(TalonFXSignal.CLOSED_LOOP_REFERENCE, 100);
        MASTER_ANGLE_MOTOR.registerSignal(TalonFXSignal.MOTOR_VOLTAGE, 50);
        MASTER_ANGLE_MOTOR.registerSignal(TalonFXSignal.STATOR_CURRENT, 50);
        MASTER_ANGLE_MOTOR.registerSignal(TalonFXSignal.POSITION, 100);
//        MASTER_ANGLE_MOTOR.registerSignal(TalonFXSignal.ROTOR_POSITION, 100);
    }

    private static void configureFollowerAngleMotor() {
        final TalonFXConfiguration config = new TalonFXConfiguration();

        config.Audio.BeepOnBoot = false;
        config.Audio.BeepOnConfig = false;

        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = ANGLE_MOTORS_CURRENT_LIMIT;

        FOLLOWER_ANGLE_MOTOR.applyConfiguration(config);

        final Follower followerRequest = new Follower(MASTER_ANGLE_MOTOR.getID(), ANGLE_MOTORS_FOLLOWER_ALIGNMENT_TO_MASTER);
        FOLLOWER_ANGLE_MOTOR.setControl(followerRequest);

        FOLLOWER_ANGLE_MOTOR.registerSignal(TalonFXSignal.MOTOR_VOLTAGE, 50);
        FOLLOWER_ANGLE_MOTOR.registerSignal(TalonFXSignal.STATOR_CURRENT, 50);
    }

    private static void configureMasterIntakeMotor() {
        final TalonFXConfiguration config = new TalonFXConfiguration();

        config.Audio.BeepOnBoot = false;
        config.Audio.BeepOnConfig = false;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        config.Feedback.SensorToMechanismRatio = INTAKE_MOTOR_GEAR_RATIO;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = INTAKE_MOTORS_STATOR_CURRENT_LIMIT;
        config.CurrentLimits.SupplyCurrentLimit = INTAKE_MOTORS_SUPPLY_CURRENT_LIMIT;

        MASTER_INTAKE_MOTOR.applyConfiguration(config);
        MASTER_INTAKE_MOTOR.setPhysicsSimulation(INTAKE_SIMULATION);

        MASTER_INTAKE_MOTOR.registerSignal(TalonFXSignal.VELOCITY, 50);
        MASTER_INTAKE_MOTOR.registerSignal(TalonFXSignal.CLOSED_LOOP_REFERENCE, 50);
        MASTER_INTAKE_MOTOR.registerSignal(TalonFXSignal.MOTOR_VOLTAGE, 50);
        MASTER_INTAKE_MOTOR.registerSignal(TalonFXSignal.STATOR_CURRENT, 50);
        MASTER_INTAKE_MOTOR.registerSignal(TalonFXSignal.POSITION, 50);
    }

    private static void configureFollowerIntakeMotor() {
        final TalonFXConfiguration config = new TalonFXConfiguration();

        config.Audio.BeepOnBoot = false;
        config.Audio.BeepOnConfig = false;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = INTAKE_MOTORS_STATOR_CURRENT_LIMIT;
        config.CurrentLimits.SupplyCurrentLimit = INTAKE_MOTORS_SUPPLY_CURRENT_LIMIT;

        FOLLOWER_INTAKE_MOTOR.applyConfiguration(config);

        final Follower followerRequest = new Follower(MASTER_INTAKE_MOTOR.getID(), INTAKE_MOTORS_FOLLOWER_ALIGNMENT_TO_MASTER);
        FOLLOWER_INTAKE_MOTOR.setControl(followerRequest);

        FOLLOWER_INTAKE_MOTOR.registerSignal(TalonFXSignal.MOTOR_VOLTAGE, 50);
        FOLLOWER_INTAKE_MOTOR.registerSignal(TalonFXSignal.STATOR_CURRENT, 50);
    }

    private static void configureAngleEncoder() {
        final CANcoderConfiguration config = new CANcoderConfiguration();

        config.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
        config.MagnetSensor.MagnetOffset = -0.22802734375;
        config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;

        ANGLE_ENCODER.applyConfiguration(config);
        ANGLE_ENCODER.setSimulationInputsFromTalonFX(MASTER_ANGLE_MOTOR);

        ANGLE_ENCODER.registerSignal(CANcoderSignal.POSITION, 100);
        ANGLE_ENCODER.registerSignal(CANcoderSignal.VELOCITY, 50);
    }

    public enum IntakeState {
        REST(0, MAXIMUM_ANGLE, 1),
        OPEN(0, MINIMUM_ANGLE, 1.2),
        CLOSE(0, Rotation2d.fromDegrees(110), 1),
        POWERED_OPEN(7, MINIMUM_ANGLE, 1),
        POWERED_CLOSE(4, Rotation2d.fromDegrees(110), 0.7),
        REVERSE_POWERED_OPEN(-3, MINIMUM_ANGLE, 1),
        ASSIST_OPEN(-2, MINIMUM_ANGLE, 1),
        AUTONOMOUS_INTAKE(5, MINIMUM_ANGLE, 1.4);

        public final double targetVoltage;
        public final Rotation2d targetAngle;
        public final double speedScalar;

        IntakeState(double targetVoltage, Rotation2d targetAngle, double speedScalar) {
            this.targetVoltage = targetVoltage;
            this.targetAngle = targetAngle;
            this.speedScalar = speedScalar;
        }
    }
}