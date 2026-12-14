package first.robot;

import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;

import first.robot.mechanisms.swerve.Drivetrain;
import first.robot.mechanisms.swerve.GyroIO;
import first.robot.mechanisms.swerve.GyroIOPigeon2;
import first.robot.mechanisms.swerve.SwerveModuleIOSim;
import first.robot.mechanisms.swerve.SwerveModuleIOTalonFX;
import first.robot.utils.JoystickInputHelper;

@Logged
public class Robot extends LoggedOpModeRobot {
	//Command scheduler
	private final Scheduler scheduler = Scheduler.getDefault();

    //Subsystems
    public final Drivetrain drivetrain;

	public Robot() {
		// Configure AdvantageKit logging
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
                "GitDirty",
                switch (BuildConstants.DIRTY) {
                    case 0 -> "All changes committed";
                    case 1 -> "Uncommitted changes";
                    default -> "Unknown";
                });
		switch(Constants.ROBOT_TYPE) {
			case SIM_2027:
				Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
				break;
			case IMAGINARY_PHYSICAL_ROBOT_2027:
				Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
				Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
				break;
		}
		Logger.start();

		// Create subsystems
        switch(Constants.ROBOT_TYPE) {
            case SIM_2027:
                drivetrain = new Drivetrain(new SwerveModuleIOSim(), new SwerveModuleIOSim(), new SwerveModuleIOSim(), new SwerveModuleIOSim(), new GyroIO() {});
                break;
            case IMAGINARY_PHYSICAL_ROBOT_2027:
                drivetrain = new Drivetrain(new SwerveModuleIOTalonFX(Constants.SWERVE_MODULE_FL_CONFIG), new SwerveModuleIOTalonFX(Constants.SWERVE_MODULE_FR_CONFIG), 
                    new SwerveModuleIOTalonFX(Constants.SWERVE_MODULE_BL_CONFIG), new SwerveModuleIOTalonFX(Constants.SWERVE_MODULE_BR_CONFIG), new GyroIOPigeon2());
                break;
            default:
                drivetrain = null;
                break;
        }
	}

	@Override
	public void robotPeriodic() {
		// Run scheduler
		scheduler.run();

		// Update telemetry
		Epilogue.update(this);
	}
}
