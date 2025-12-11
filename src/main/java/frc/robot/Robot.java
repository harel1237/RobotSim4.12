package frc.robot;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Robot extends TimedRobot {
    private SwerveModule frontLeft;
    private SwerveModule frontRight;
    private SwerveModule backLeft;
    private SwerveModule backRight;

    private final Joystick joyStick = new Joystick(0);
    CANBus canBus = new CANBus("");

    // --- SWERVE MATH OBJECTS ---

    // 1. Kinematics: Where are the wheels relative to the center? (Meters)
    // Assuming a square robot 0.6m x 0.6m
    private final Translation2d flLoc = new Translation2d(0.3, 0.3);
    private final Translation2d frLoc = new Translation2d(0.3, -0.3);
    private final Translation2d blLoc = new Translation2d(-0.3, 0.3);
    private final Translation2d brLoc = new Translation2d(-0.3, -0.3);

    private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(flLoc, frLoc, blLoc, brLoc);

    // 2. Odometry: Tracks robot position on field
    private SwerveDriveOdometry odometry;

    // 3. Field: The Visualizer
    private final Field2d m_field = new Field2d();

    // 4. Simulated Gyro Angle (Because we don't have a real gyro in sim easily)
    private Rotation2d simGyroAngle = new Rotation2d();

    @Override
    public void robotInit() {
        frontLeft = new SwerveModule(5, 6, 1, "FrontLeft", 0.0, canBus);
        frontRight = new SwerveModule(1, 2, 2, "FrontRight", 0.0, canBus);
        backLeft = new SwerveModule(3, 4, 3, "BackLeft", 0.0, canBus);
        backRight = new SwerveModule(7, 8, 4, "BackRight", 0.0, canBus);

        seedAll();

        // Init Odometry at (0,0) with 0 rotation
        odometry = new SwerveDriveOdometry(
                kinematics,
                new Rotation2d(0),
                getModulePositions(),
                new Pose2d(0, 0, new Rotation2d(0))
        );

        // Put the Field on the dashboard
        SmartDashboard.putData("Field", m_field);
    }

    private void seedAll() {
        frontLeft.seedEncoder();
        frontRight.seedEncoder();
        backLeft.seedEncoder();
        backRight.seedEncoder();
    }

    private SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[]{
                frontLeft.getPosition(), frontRight.getPosition(),
                backLeft.getPosition(), backRight.getPosition()
        };
    }

    @Override
    public void robotPeriodic() {
        // Continuously update where the robot thinks it is
        // NOTE: In a real robot, replace 'simGyroAngle' with 'gyro.getRotation2d()'
        odometry.update(simGyroAngle, getModulePositions());

        // Update the visualizer
        m_field.setRobotPose(odometry.getPoseMeters());

        SmartDashboard.putNumber("FL Angle", frontLeft.getRawAngle());
        SmartDashboard.putNumber("FR Angle", frontRight.getRawAngle());
        SmartDashboard.putNumber("BL Angle", backLeft.getRawAngle());
        SmartDashboard.putNumber("BR Angle", backRight.getRawAngle());

    }

    @Override
    public void teleopInit() {
        seedAll();
    }

    @Override
    public void teleopPeriodic() {
        // 1. Get Inputs
        // Left Stick Y (Axis 1) = Forward/Backward
        double xSpeed = -joyStick.getRawAxis(1) * 4.5; // Max 4.5 m/s

        // Left Stick X (Axis 0) = Strafe Left/Right
        double ySpeed = -joyStick.getRawAxis(0) * 4.5;

        // Right Stick X (Axis 4) = Rotate
        double rot = -joyStick.getRawAxis(4) * 3.0; // Max 3 radians/sec

        // 2. Calculate "ChassisSpeeds"
        // This combines all three inputs into one movement vector
        ChassisSpeeds speeds = new ChassisSpeeds(xSpeed, ySpeed, rot);

        // 3. Convert to Module States (The math happens here)
        SwerveModuleState[] moduleStates = kinematics.toSwerveModuleStates(speeds);

        // 4. Normalize (If we ask for 100% speed + 100% turn, scale it down so it's possible)
        SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, 4.5);

        // 5. Send to Modules
        frontLeft.setDesiredState(moduleStates[0]);
        frontRight.setDesiredState(moduleStates[1]);
        backLeft.setDesiredState(moduleStates[2]);
        backRight.setDesiredState(moduleStates[3]);
    }

    @Override
    public void simulationPeriodic() {
        // This acts as the "Physics Engine"
        // We calculate where the robot SHOULD be based on the joystick inputs
        // and force the Odometry to update.

        double xSpeed = -joyStick.getRawAxis(1) * 2.0;
        double ySpeed = -joyStick.getRawAxis(0) * 2.0;
        double rotSpeed = -joyStick.getRawAxis(4) * 3.0;

        ChassisSpeeds simSpeeds = new ChassisSpeeds(xSpeed, ySpeed, rotSpeed);

        // Calculate the change in position for 20ms (0.02s) loop time
        Pose2d currentPose = odometry.getPoseMeters();

        // This math creates a "Twist" (change in position)
        Pose2d nextPose = currentPose.exp(
                new edu.wpi.first.math.geometry.Twist2d(
                        simSpeeds.vxMetersPerSecond * 0.02,
                        simSpeeds.vyMetersPerSecond * 0.02,
                        simSpeeds.omegaRadiansPerSecond * 0.02
                )
        );

        // Update the Simulated Gyro so we can spin
        simGyroAngle = nextPose.getRotation();

        // Force the odometry to the new position
        odometry.resetPosition(simGyroAngle, getModulePositions(), nextPose);
    }

    @Override
    public void disabledInit() {
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }

    @Override
    public void autonomousInit() {
    }

    @Override
    public void autonomousPeriodic() {
    }

    @Override
    public void disabledPeriodic() {
    }

    @Override
    public void testInit() {
    }

    @Override
    public void testPeriodic() {
    }

    @Override
    public void simulationInit() {
    }
}