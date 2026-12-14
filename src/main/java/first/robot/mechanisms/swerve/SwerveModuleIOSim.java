package first.robot.mechanisms.swerve;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import first.robot.Constants;

public class SwerveModuleIOSim implements SwerveModuleIO {
    private final DCMotor driveMotor = DCMotor.getKrakenX60Foc(1);
    private final DCMotor turnMotor = DCMotor.getKrakenX44Foc(1);

    private double driveVolts = 0.0;
    private double driveFFwdVolts = 0.0;
    private double turnVolts = 0.0;

    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;

    private final PIDController drivePID;
    private final PIDController turnPID;

    private final SimpleMotorFeedforward driveFFwd;

    private boolean driveUseClosedLoop = false;
    private boolean turnUseClosedLoop = false;

    public SwerveModuleIOSim() {
        // singleJointedArmFromPhysicalConstants is intended to replace createDcMotorSystem
        // this swerve module is not actually an arm, but this just uses the same math as we want
        driveSim = new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(driveMotor, 0.025, Constants.DRIVE_REDUCTION), driveMotor);
        turnSim = new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(turnMotor, 0.025, Constants.TURN_REDUCTION), turnMotor);

        //Create controllers
        drivePID = new PIDController(Constants.MODULE_DRIVE_PID_KP, Constants.MODULE_DRIVE_PID_KI, Constants.MODULE_DRIVE_PID_KD);
        turnPID = new PIDController(Constants.MODULE_TURN_PID_KP, Constants.MODULE_TURN_PID_KI, Constants.MODULE_TURN_PID_KD);
        driveFFwd = new SimpleMotorFeedforward(Constants.MODULE_DRIVE_FFWD_KS, Constants.MODULE_DRIVE_FFWD_KV, Constants.MODULE_DRIVE_FFWD_KA);

        //Enable continuous input (wraparound)
        turnPID.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void updateInputs(SwerveModuleIOInputs inputs) {
        if (driveUseClosedLoop) {
			driveVolts = driveFFwdVolts + drivePID.calculate(driveSim.getAngularVelocity());
		} else {
			drivePID.reset();
		}

		if (turnUseClosedLoop) {
			turnVolts = turnPID.calculate(turnSim.getAngularPosition());
		} else {
			turnPID.reset();
		}

		driveSim.setInputVoltage(Math.clamp(driveVolts, -12.0f, 12.0f));
		turnSim.setInputVoltage(Math.clamp(turnVolts, -12.0f, 12.0f));

		driveSim.update(Constants.LOOP_PERIOD_SECONDS);
		turnSim.update(Constants.LOOP_PERIOD_SECONDS);

		inputs.driveAppliedVolts = driveVolts;
		inputs.driveCurrentSupplyAmps = Math.abs(driveSim.getCurrentDraw());
		inputs.drivePositionRad = driveSim.getAngularPosition();
		inputs.driveVelocityRadPerSec = driveSim.getAngularVelocity();
		inputs.driveMotorConnected = true;
		inputs.turnAppliedVolts = turnVolts;
		inputs.turnCurrentSupplyAmps = Math.abs(turnSim.getCurrentDraw());
		inputs.turnPositionRad = Rotation2d.fromRadians(turnSim.getAngularPosition());
		inputs.turnAbsPositionRad = inputs.turnPositionRad;
		inputs.turnVelocityRadPerSec = turnSim.getAngularVelocity();
		inputs.turnMotorConnected = true;
		inputs.turnAbsEncoderConnected = true;
    }

    @Override
    public void setDriveMotorVoltage(double voltage) {
        driveUseClosedLoop = false;
        driveVolts = voltage;
    }

    @Override
    public void setTurnMotorVoltage(double voltage) {
        turnUseClosedLoop = false;
        turnVolts = voltage;
    }

    @Override
    public void setDriveMotorVelocity(double velocityRadPerSec) {
        driveUseClosedLoop = true;
        drivePID.setSetpoint(velocityRadPerSec);
        driveFFwdVolts = driveFFwd.calculate(velocityRadPerSec);
    }

    @Override
    public void setTurnMotorPosition(Rotation2d position) {
        turnUseClosedLoop = true;
        turnPID.setSetpoint(position.getRadians());
    }

    @Override
    public void setDriveMotorPidGains(double kp, double ki, double kd) {
        drivePID.setPID(kp, ki, kd);
    }

    @Override
    public void setTurnMotorPidGains(double kp, double ki, double kd) {
        turnPID.setPID(kp, ki, kd);
    }

    @Override
    public void setDriveMotorFFwdGains(double ks, double kv, double ka) {
        driveFFwd.setKs(ks);
        driveFFwd.setKv(kv);
        driveFFwd.setKa(ka);
    }

    @Override
    public void setDriveMotorBrake(boolean brake) {}

    @Override
    public void setTurnMotorBrake(boolean brake) {}

    @Override
    public void stop() {
        setDriveMotorVoltage(0);
        setTurnMotorVoltage(0);
    }
}