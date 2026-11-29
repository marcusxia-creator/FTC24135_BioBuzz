package org.firstinspires.ftc.teamcode.src.Subsystems;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.blueAllianceCell1;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.blueAllianceCell2;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.redAllianceCell1;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.redAllianceCell2;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.redAllianceRobotResetPose;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.blueAllianceRobotResetPose;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.src.UniversalTools.JoystickDriveProcessor;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@Config
public class RobotDriveSubsystem extends SubsystemBase {
    private final RobotHardware robot;
    private final ElapsedTime driveTimer = new ElapsedTime();
    private final JoystickDriveProcessor joystick = new JoystickDriveProcessor(
            new JoystickDriveProcessor.JoystickResponseConfig(0.05, 2.0, 4.0, 8.0),
            new JoystickDriveProcessor.JoystickResponseConfig(0.05, 1.0, 3.0, 8.0));
    private boolean startWasPressed;
    private final double[] motorAmps = new double[4];
    private final double[] filteredAmps = new double[4];
    private boolean currentValid;
    private boolean currentFilterInitialized;
    private double maxFilteredAmps;
    private double powerScale = 1.0;

    ///DRIVE_N_TURN
    private Pose2D[] cells;
    private int selectedCell = 0;

    private final double SWITCH_MARGIN = 6.0; //inch
    public static double MANUAL_TURN_SCALE = 0.6;
    public static double HEADING_DEADBAND = 1.5;
    public static double KP_TURN = 0.02;
    public static double MAX_TURN_POWER = 0.62;


    private Pose2D robotResetPose;
    private boolean isFieldCentric;

    private ElapsedTime debounceTimer = new ElapsedTime();
    private double DEBOUNCE_THRESHOLD = 0.25;

    private Pose2D botCurrentPose2D;

    public RobotDriveSubsystem (RobotHardware robot, boolean isRedAlliance) {
        this.robot = robot;

        if (isRedAlliance) {
            this.cells = new Pose2D[] {
                    redAllianceCell1,
                    redAllianceCell2
            };
            this.robotResetPose = redAllianceRobotResetPose;
        }
        else {
            this.cells = new Pose2D[] {
                    blueAllianceCell1,
                    blueAllianceCell2
            };
            this.robotResetPose = blueAllianceRobotResetPose;
        }

        this.selectedCell = 0;
    }


    @Override
    public void periodic() {
        robot.odo.update();
    }

    public void mecanumDrive (double forward, double strafe, double turn, boolean ps, boolean start, boolean back){
        botCurrentPose2D = robot.odo.getPosition();

        if (back && debounceTimer.seconds() >= DEBOUNCE_THRESHOLD) { ///How do add debounce timer?
            debounceTimer.reset();
            robot.odo.setPosition(robotResetPose);
        }

        double dt = Math.min(driveTimer.seconds(), 0.05);
        driveTimer.reset();
        JoystickDriveProcessor.Output input = joystick.update(forward, strafe, ps ? 0.0 : turn, dt);
        forward = input.forward;
        strafe = input.strafe;
        turn = input.turn * MANUAL_TURN_SCALE;

        if (start && !startWasPressed) {
            isFieldCentric = !isFieldCentric;
        }
        startWasPressed = start;

        if (isFieldCentric) {
            double botHeadingRad = -botCurrentPose2D.getHeading(AngleUnit.RADIANS);
            double cos = Math.cos(botHeadingRad);
            double sin = Math.sin(botHeadingRad);

            double rotX = strafe * cos - forward * sin;
            double rotY = strafe * sin + forward * cos;

            forward = rotY;
            strafe = rotX;
        }

        selectedCell = chooseCell(
                botCurrentPose2D.getX(DistanceUnit.INCH),
                botCurrentPose2D.getY(DistanceUnit.INCH),
                selectedCell
        );

        Pose2D targetCell = cells[selectedCell];

        double error = wrapDegrees(
                getTargetHeading(botCurrentPose2D.getX(DistanceUnit.INCH), botCurrentPose2D.getY(DistanceUnit.INCH), targetCell)
                        - botCurrentPose2D.getHeading(AngleUnit.DEGREES)
        );

        if (ps) {
            turn = Math.abs(error) < HEADING_DEADBAND
                    ? 0.0 : Range.clip(-KP_TURN * error, -MAX_TURN_POWER, MAX_TURN_POWER);
        }

        double frontLeft = forward + strafe + turn;
        double frontRight = forward - strafe - turn;
        double backLeft = forward - strafe + turn;
        double backRight = forward + strafe - turn;
        double max = Math.max(Math.abs(frontLeft), Math.max(Math.abs(frontRight),
                Math.max(Math.abs(backLeft), Math.abs(backRight))));

        updateCurrentLimit(dt);
        double scale = powerScale / Math.max(1.0, max);
        writeMotorPowers(frontLeft * scale, frontRight * scale, backLeft * scale, backRight * scale);
    }

    private void updateCurrentLimit(double dt) {

        motorAmps[0] = robot.frontLeftMotor.getCurrent(CurrentUnit.AMPS);
        motorAmps[1] = robot.frontRightMotor.getCurrent(CurrentUnit.AMPS);
        motorAmps[2] = robot.backLeftMotor.getCurrent(CurrentUnit.AMPS);
        motorAmps[3] = robot.backRightMotor.getCurrent(CurrentUnit.AMPS);

        currentValid = true;
        for (double amps : motorAmps) {
            currentValid &= Double.isFinite(amps) && amps >= 0.0;
        }

        if (currentValid) {
            double filterSeconds = RobotActionConfig.DRIVE_CURRENT_FILTER_SECONDS;
            double alpha = 1.0;
            if (currentFilterInitialized && filterSeconds > 0.0) {
                alpha = -Math.expm1(-dt / filterSeconds);
            }

            maxFilteredAmps = 0.0;
            for (int i = 0; i < motorAmps.length; i++) {
                filteredAmps[i] += alpha * (motorAmps[i] - filteredAmps[i]);
                maxFilteredAmps = Math.max(maxFilteredAmps, filteredAmps[i]);
            }
            currentFilterInitialized = true;
        }

        if (!RobotActionConfig.DRIVE_CURRENT_LIMIT_ENABLED) {
            powerScale = 1.0;
        } else if (currentValid) {
            if (maxFilteredAmps > RobotActionConfig.DRIVE_CURRENT_REDUCE_AMPS) {
                powerScale -= Math.max(0.0, RobotActionConfig.DRIVE_SCALE_REDUCE_PER_SECOND) * dt;
            } else if (maxFilteredAmps < RobotActionConfig.DRIVE_CURRENT_RECOVER_AMPS) {
                powerScale += Math.max(0.0, RobotActionConfig.DRIVE_SCALE_RECOVER_PER_SECOND) * dt;
            }
            powerScale = Range.clip(powerScale, 0.0, 1.0);
        }
    }

    public void addCurrentTelemetry(Telemetry telemetry) {
        telemetry.addData("Drive amps (FL / FR / BL / BR)", "%.2f / %.2f / %.2f / %.2f",
                motorAmps[0], motorAmps[1], motorAmps[2], motorAmps[3]);
        telemetry.addData("Drive filtered amps (FL / FR / BL / BR)",
                "%.2f / %.2f / %.2f / %.2f",
                filteredAmps[0], filteredAmps[1], filteredAmps[2], filteredAmps[3]);
        if (currentValid) {
            telemetry.addData("Drive peak filtered amps", "%.2f", maxFilteredAmps);
        } else {
            telemetry.addData("Drive current", "No valid sample");
        }
        telemetry.addData("Drive power scale", "%.2f (%s)", powerScale,
                RobotActionConfig.DRIVE_CURRENT_LIMIT_ENABLED ? "limiter on" : "logging only");
    }

    public void stop() {
        writeMotorPowers(0.0, 0.0, 0.0, 0.0);
        powerScale = 1.0;
        currentValid = false;
        currentFilterInitialized = false;
        joystick.reset();
        driveTimer.reset();
    }

    private void writeMotorPowers(double frontLeft, double frontRight,
                                  double backLeft, double backRight) {
        robot.frontLeftMotor.setPower(frontLeft);
        robot.frontRightMotor.setPower(frontRight);
        robot.backLeftMotor.setPower(backLeft);
        robot.backRightMotor.setPower(backRight);
    }

    private int chooseCell(double x, double y, int current) {
        int closest = current;
        double currentDistance = distanceToCell(x, y, cells[current]);
        double bestDistance = currentDistance;

        for (int i = 0; i < cells.length; i++) {
            double distance = distanceToCell(x, y, cells[i]);

            if (distance < bestDistance) {
                bestDistance = distance;
                closest = i;
            }
        }

        if (closest != current && bestDistance + SWITCH_MARGIN < currentDistance) {
            return closest;
        }

        return current;
    }

    private double distanceToCell (double x, double y, Pose2D cell) {
        double dx = cell.getX(DistanceUnit.INCH) - x;
        double dy = cell.getY(DistanceUnit.INCH) - y;

        return Math.hypot(dx, dy);
    }

    private double getTargetHeading(double x, double y, Pose2D targetCell) {
        double dx = targetCell.getX(DistanceUnit.INCH) - x;
        double dy = targetCell.getY(DistanceUnit.INCH) - y;
        return Math.toDegrees(Math.atan2(dy, dx));// + 180;
    }

    private double wrapDegrees(double angle) {
        return ((angle + 180) % 360 + 360) % 360 - 180;
    }

    public Pose2D getCurrentPose2D () {
        return botCurrentPose2D;
    }

}
