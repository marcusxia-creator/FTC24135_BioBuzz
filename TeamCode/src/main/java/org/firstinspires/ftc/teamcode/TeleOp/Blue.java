package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.src.Commands.RobotDriveCommand;
import org.firstinspires.ftc.teamcode.src.Subsystems.ControlSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.Localization;
import org.firstinspires.ftc.teamcode.src.Subsystems.RobotDriveSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.src.UniversalTools.PowerCalc;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@Config
@TeleOp(name = "BLUE 🐧🔵", group = "TeleOp")
public class Blue extends CommandOpMode {
    private RobotDriveSubsystem robotDrive;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;
    private TransferSubsystem transfer;
    private ControlSubsystem controls;
    private GamepadEx gamepad1Ex;
    private GamepadEx gamepad2Ex;
    private RobotHardware robot;
    private PowerCalc powerCalc;
    private LimelightSubsystem limelight;
    private Localization localization;

    public static double actualShooterRPM;

    private final ElapsedTime driveTimer = new ElapsedTime();

    private final boolean isRedAlliance = false;

    @Override
    public void initialize() {
        robot = new RobotHardware(hardwareMap);
        robot.init();

        powerCalc = new PowerCalc();

        limelight = new LimelightSubsystem(robot);
        limelight.init(false);

        localization = new Localization(robot);

        robotDrive = new RobotDriveSubsystem(robot, localization,limelight);
        intake = new IntakeSubsystem(robot);
        transfer = new TransferSubsystem(robot);
        shooter = new ShooterSubsystem(robot, localization,powerCalc);
        controls = new ControlSubsystem();

        gamepad1Ex = new GamepadEx(gamepad1);
        gamepad2Ex = new GamepadEx(gamepad2);

        telemetry=new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        // Right stick X/Y moves and left stick X rotates; either driver can take over each axis.
        robotDrive.setDefaultCommand(new RobotDriveCommand(
                robotDrive,
                () -> Math.abs(gamepad1Ex.getRightY()) > 0.05
                        ? -gamepad1Ex.getRightY() : -gamepad2Ex.getRightY(),
                () -> Math.abs(gamepad1Ex.getRightX()) > 0.05
                        ? gamepad1Ex.getRightX() : gamepad2Ex.getRightX(),
                () -> Math.abs(gamepad1Ex.getLeftX()) > 0.05
                        ? gamepad1Ex.getLeftX() : gamepad2Ex.getLeftX(),
                () -> gamepad1Ex.getButton(GamepadKeys.Button.PS) || gamepad2Ex.getButton(GamepadKeys.Button.PS) || (gamepad1Ex.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) >= 0.6) || (gamepad2Ex.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) >= 0.6),
                () -> gamepad1Ex.getButton(GamepadKeys.Button.START) || gamepad2Ex.getButton(GamepadKeys.Button.START),
                () -> gamepad1Ex.getButton(GamepadKeys.Button.BACK) || gamepad2Ex.getButton(GamepadKeys.Button.BACK)
        ));

        controls.configureControls(gamepad1Ex, gamepad2Ex, intake, shooter, transfer);
    }

    @Override
    public void preRun() {
        intake.setInitialServoPositions();
        //shooter.closePollenGate();
        driveTimer.reset();
    }

    @Override
    public void run() {

        double dt = driveTimer.seconds();
        driveTimer.reset();

        super.run();
        double targetShooterRPM = shooter.getTargetRPM();
        double currentShooterRPM = shooter.getCurrentShooterRPM();
        double actualShooterTicksPerSecond = shooter.getShooterTicksPerSecond();

        Pose2D pose = localization.getPosition();
        double xPos = pose.getX(DistanceUnit.INCH);
        double yPos = pose.getY(DistanceUnit.INCH);
        double heading = pose.getHeading(AngleUnit.DEGREES);

        actualShooterRPM = Math.abs(ShooterSubsystem.ticksPerSecondToRPM(actualShooterTicksPerSecond));
        telemetry.addData("Loop Frequency Hz", "%.1f", loopFrequencyHz(dt));
        telemetry.addData("Run time timer type shi", getRuntime());
        telemetry.addData("PoseX", "%.1f", xPos);
        telemetry.addData("PoseY", "%.1f", yPos);
        telemetry.addData("Heading", "%.1f", heading);
        telemetry.addData("Target Error", "%.1f", robotDrive.getTargetError());

        telemetry.addData("Intake Target Power", "%.1f", intake.getIntakeMotorPower());
        telemetry.addData("Intake Active Power", "%.2f", robot.intakeMotor.getPower());
        telemetry.addData("Intake velocity", intake.getSampledIntakeTicksPerSecond());
        telemetry.addData("Intake RPM", "%.1f", intake.getIntakeRPM());
        telemetry.addLine("--- SHOOTER TELEMETRY ---");
        telemetry.addData("Shooter Target RPM", "%.1f", targetShooterRPM);
        telemetry.addData("Shooter Current RPM", "%.1f", currentShooterRPM);
        telemetry.addData("Shooter On", shooter.isShooterOn());
        telemetry.addData("Shooter Ready", shooter.isFlywheelReady());
        telemetry.addData("transfer target tick per second", transfer.getSampledTransferTicksPerSecond());
        telemetry.addData("Right Flywheel RPM", actualShooterRPM);
        telemetry.addData("Right Flywheel TPS", actualShooterTicksPerSecond);
        telemetry.addData("Shooter power", robot.rightShooterMotor.getPower());
        telemetry.addData("Shooter zone", powerCalc.getZone());
        telemetry.addData("Distance to shoot", powerCalc.getDistance());
        telemetry.addLine("---TRANSFER TELEMETRY---");
        telemetry.addData("Transfer At Speed", transfer.isTransferReady());
        telemetry.addData("Transfer Running", transfer.isTransferRunning());
        telemetry.addData("Transfer Target RPM", transfer.getTransferTargetRPM());
        telemetry.addData("Transfer Current RPM", transfer.getTransferCurrentRPM());
        telemetry.addData("Shooter Encoder Position", shooter.getShooterEncoderPosition());
        telemetry.addLine("--- LIMELIGHT---");
        telemetry.addData("isTipped", limelight.isTipped(25));
        telemetry.addData("tx", limelight.getTxToCenter());
        telemetry.update();

        if (limelight.isTipped(25)) {
            robot.LED.setPosition(1);
        }
        else {
            robot.LED.setPosition(0);
        }
    }
    ///helper method to select the axis from either gamepad1 or gamepad2, prioritizing gamepad1 if it has a non-zero input.
    private static double selectAxis(double primary, double secondary) {
        return Math.abs(primary) > 0.05 ? primary : secondary;
    }

    private static double loopFrequencyHz(double dt) {
        return dt > 0.0 ? 1.0 / dt : 0.0;
    }
}
