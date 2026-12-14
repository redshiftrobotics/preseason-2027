package first.robot.mechanisms.swerve;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import first.robot.Constants;
import first.robot.mechanisms.swerve.SwerveModuleIOInputsAutoLogged;

public class SwerveModule {
    //IO layer
    private SwerveModuleIO io;
    private SwerveModuleIOInputsAutoLogged inputs = new SwerveModuleIOInputsAutoLogged();

    //Properties
    private Translation2d distanceFromRobotCenter;
    private String moduleName;

    //Target stage storage
    private SwerveModuleVelocity targetVelocity = new SwerveModuleVelocity();
    
    public SwerveModule(SwerveModuleIO io, Translation2d distanceFromRobotCenter, String moduleName) {
        //Set properties
        this.io = io;
        this.distanceFromRobotCenter = distanceFromRobotCenter;
        this.moduleName = moduleName;

        //Configure motor gains
        io.setDriveMotorPidGains(Constants.MODULE_DRIVE_PID_KP, Constants.MODULE_DRIVE_PID_KI, Constants.MODULE_DRIVE_PID_KD);
        io.setTurnMotorPidGains(Constants.MODULE_TURN_PID_KP, Constants.MODULE_TURN_PID_KI, Constants.MODULE_TURN_PID_KD);
        io.setDriveMotorFFwdGains(Constants.MODULE_DRIVE_FFWD_KS, Constants.MODULE_DRIVE_FFWD_KV, Constants.MODULE_DRIVE_FFWD_KA);

        //Enable default braking
        io.setDriveMotorBrake(true);
        io.setTurnMotorBrake(true);
    }

    public void updateInputs() {
        Logger.processInputs("Drive/SwerveModule" + moduleName, inputs);
        io.updateInputs(inputs);
    }
    
    public Translation2d getDistanceFromRobotCenter() {
        return distanceFromRobotCenter;
    }

    public SwerveModulePosition getCurrentModulePosition() {
        return new SwerveModulePosition(inputs.drivePositionRad * Constants.WHEEL_RADIUS_METERS, inputs.turnAbsPositionRad);
    }

    public SwerveModuleVelocity getMeasuredModuleVelocity() {
        return new SwerveModuleVelocity(inputs.driveVelocityRadPerSec * Constants.WHEEL_RADIUS_METERS, inputs.turnAbsPositionRad);
    }

    public SwerveModuleVelocity getTargetModuleVelocity() {
        return targetVelocity;
    }

    public void setTargetModuleVelocity(SwerveModuleVelocity targetVelocity) {
        //Optimize the velocity to minimize heading change and apply cosine scaling for smoother driving
        this.targetVelocity = targetVelocity.optimize(inputs.turnAbsPositionRad).cosineScale(inputs.turnAbsPositionRad);

        //Apply
        io.setDriveMotorVelocity(this.targetVelocity.velocity / Constants.WHEEL_RADIUS_METERS);
        io.setTurnMotorPosition(this.targetVelocity.angle);
    }

    public void stop() {
        io.stop();
    }
}