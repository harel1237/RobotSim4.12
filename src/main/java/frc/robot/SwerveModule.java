package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class SwerveModule {

    private final SparkFlex driveMotor;
    private final SparkFlex steerMotor;
    private final CANcoder angleSensor;
    private final SparkClosedLoopController steerPIDController;
    private final double angleOffset; // The reading when wheel is straight forward


    // TUNING REQUIRED:
    // SDS MK4i L2 ~= 21.4
    // REV MaxSwerve ~= 47.0
    private final double STEER_GEAR_RATIO = 12.8; // Gear ratio of the wheels;
    private final double DRIVE_METERS_PER_ROTATION = 0.047;

    public SwerveModule(int driveId, int steerId, int sensorId, String name, double offset, CANBus canBus) {
        driveMotor = new SparkFlex(driveId, SparkLowLevel.MotorType.kBrushless);
        steerMotor = new SparkFlex(steerId, SparkLowLevel.MotorType.kBrushless);
        angleSensor = new CANcoder(sensorId, canBus);
        this.angleOffset = offset;

        SparkFlexConfig steerConfig = new SparkFlexConfig();

        // Config PID
        steerConfig.closedLoop
                .p(0.1)
                .i(0.0)
                .d(0.0)
                .outputRange(-0.5, 0.5);
        steerMotor.configure(steerConfig, SparkBase.ResetMode.kResetSafeParameters, SparkBase.PersistMode.kPersistParameters);
        steerPIDController = steerMotor.getClosedLoopController();

        SparkFlexConfig driveConfig = new SparkFlexConfig();
        driveConfig.encoder.positionConversionFactor(DRIVE_METERS_PER_ROTATION);
        driveConfig.encoder.velocityConversionFactor(DRIVE_METERS_PER_ROTATION / 60.0); // Meters per sec
        driveMotor.configure(driveConfig, SparkBase.ResetMode.kResetSafeParameters, SparkBase.PersistMode.kPersistParameters);

        SmartDashboard.putNumber(name + " Angle ID: " + sensorId, 0.0);


    }



    /**
     * 1. Reads Absolute Position.
     * 2. Subtracts the Offset (to find "True 0").
     * 3. Seeds the SparkFlex.
     */
    public void seedEncoder() {
        // Get Absolute Position (Raw from sensor)
        double absPosition = angleSensor.getAbsolutePosition().getValueAsDouble();

        // Adjust for the offset we found
        // Ex: If Sensor reads 0.1, and Offset is 0.1, result is 0.0 (Correctly Forward)
        double adjustedPosition = absPosition - angleOffset;

        // Convert to Motor Rotations
        double motorRotations = adjustedPosition * STEER_GEAR_RATIO;

        // Seed the internal encoder
        steerMotor.getEncoder().setPosition(motorRotations);
    }

    public void setDesiredState(SwerveModuleState desiredState) {
        // 1. Optimize the state.
        // This calculates if it's faster to spin the wheel 180 deg or just reverse the motor.
        Rotation2d currentAngle = Rotation2d.fromRotations(steerMotor.getEncoder().getPosition());
        SwerveModuleState optimizedState = SwerveModuleState.optimize(desiredState, currentAngle);

        // 2. Drive Motor Control (Open Loop / Percent Output for simplicity)
        // Adjust "4.5" to your robot's max physical speed in m/s
        driveMotor.set(optimizedState.speedMetersPerSecond / 4.5);

        // 3. Steer Motor Control
        double targetRotations = optimizedState.angle.getRotations();
        steerPIDController.setReference(targetRotations, SparkBase.ControlType.kPosition);
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
                driveMotor.getEncoder().getPosition(), // Distance driven
                Rotation2d.fromRotations(steerMotor.getEncoder().getPosition()) // Angle
        );
    }

    public void holdForward() {
        steerPIDController.setReference(0, SparkBase.ControlType.kPosition);
    }

    // This returns the RAW value to help you find the offsets
    public double getRawAngle() {
        return angleSensor.getAbsolutePosition().getValueAsDouble();
    }

    public void stop() {
        driveMotor.set(0.0);
        steerMotor.set(0.0);
    }



    //Drive Program.
    public void driveMotor(double speed) {
        driveMotor.set(speed);
    }
}
