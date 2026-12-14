package first.robot.opmodes;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

import first.robot.Constants;
import first.robot.Robot;
import first.robot.utils.JoystickInputHelper;

@Teleop(name = "Default Tele-Op")
public class TeleOpMode extends PeriodicOpMode {
    // Controller and input helper
    //
    // Note: if these were shared across multiple op modes, they would go in Robot to be idiomatic
    // They are placed here because this is the only op mode, but also the only one using the controller.
    private final CommandXboxController driverController = new CommandXboxController(Constants.DRIVER_CONTROLLER_PORT_ID);
    private JoystickInputHelper inputHelper;

    // Received robot instance
    private final Robot robot;

    public TeleOpMode(Robot robot) {
        // Store robot
        this.robot = robot;

        // Configure controller bindings
        configureBindings();
    }

    public void configureBindings() {
        // Set up joystick helper
        inputHelper = new JoystickInputHelper(() -> -driverController.getLeftY(), () -> -driverController.getLeftX(), () -> -driverController.getRightX());
        
        // Set default drive command
        robot.drivetrain.setDefaultCommand(robot.drivetrain.teleOpDrive(inputHelper));

        // Driver triggers
        driverController.a().onTrue(robot.drivetrain.toggleFieldRelativeDriving());
        driverController.x().onTrue(robot.drivetrain.stopRobot());
    }

    @Override
    public void periodic() {
        // Run drivetrain periodic callback
        robot.drivetrain.periodic();
    }

    @Override
    public void end() {
        Scheduler.getDefault().schedule(robot.drivetrain.stopRobot());
    }
}
