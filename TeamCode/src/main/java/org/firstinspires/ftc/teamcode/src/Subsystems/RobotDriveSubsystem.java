package org.firstinspires.ftc.teamcode.src.Subsystems;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.cell1;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.cell2;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.resetPose;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.shooterOffsetX;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.shooterOffsetY;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;

import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@Config
public class RobotDriveSubsystem extends SubsystemBase {
    double lastForward;
    double lastStrafe;
    double lastTurn;
    private LimelightSubsystem limelight;
    private RobotHardware robot;
    private Localization localization;

    ///DRIVE_N_TURN
    private Pose2D[] cells;
    private int selectedCell = 0;

    private final double SWITCH_MARGIN = 6.0; //inch
    private final double STICK_DEADBAND = 0.05;
    public static double MANUAL_TURN_SCALE = 0.6;
    public static double HEADING_DEADBAND = 0.8; ///plus minus
    public static double MARGIN_HEADING = 12.0;
    public static double KP_TURN = 0.02; ///0.1
    public static double KI_TURN = 0.0;
    public static double KD_TURN = 0.002;

    public static double KP_MARGIN = 0.03;
    public static double KI_MARGIN = 0.0;
    public static double KD_MARGIN = 0.003;

    public static double MAX_TURN_POWER = 1.0;
    public static double MAX_MARGIN_POWER = 1.0;

    public static double minStictionPower = 0.04;
    private PIDController turnPID = new PIDController(KP_TURN, KI_TURN, KD_TURN);

    private double FLPower = 0;
    private double FRPower = 0;
    private double BLPower = 0;
    private double BRPower = 0;

    ///Limelight
    private double maxAllowedDifferenceDeg = 1.5;
    private ElapsedTime limelightLossTimer = new ElapsedTime();
    private double lastValidLimelightError = 0.0;
    private double lastHeadingDegrees = 0.0;
    private static final double LIMELIGHT_HOLD_TIME_SEC = 0.30; // 300 ms persistence threshold
    private Pose2D robotResetPose;
    private boolean isFieldCentric;

    private ElapsedTime debounceTimer = new ElapsedTime();
    private double DEBOUNCE_THRESHOLD = 0.25;

    private Pose2D botCurrentPose2D;
    private double targetHeading = 0.0;

    public RobotDriveSubsystem (RobotHardware robot ,Localization localization, LimelightSubsystem limelight) {
        this.robot = robot;
        this.localization = localization;
        this.cells = new Pose2D[] {
                cell1,
                cell2
        };
        this.robotResetPose = resetPose;
        this.limelight = limelight;
        this.selectedCell = 0;
    }

    public void mecanumDrive (double forward, double strafe, double turn, boolean ps, boolean start, boolean back){
        botCurrentPose2D = localization.getPosition();

        ///REMEMBER TO COMMENT THIS
        turnPID.setP(KP_TURN);
        turnPID.setI(KI_TURN);
        turnPID.setD(KD_TURN);


        if (back && debounceTimer.seconds() >= DEBOUNCE_THRESHOLD) { ///How do add debounce timer?
            debounceTimer.reset();
            localization.setPosition(robotResetPose);
        }

        double lerp = 0.75;

        if (Math.abs(forward) < STICK_DEADBAND) forward = 0.0;
        if (Math.abs(strafe) < STICK_DEADBAND) strafe = 0.0;

        ///Field Centric
        if (start && debounceTimer.seconds() >= DEBOUNCE_THRESHOLD) {
            debounceTimer.reset();
            isFieldCentric = !isFieldCentric;
        }

        if (isFieldCentric) {
            double botHeadingRad = -botCurrentPose2D.getHeading(AngleUnit.RADIANS);
            double cos = Math.cos(botHeadingRad);
            double sin = Math.sin(botHeadingRad);

            double rotX = strafe * cos - forward * sin;
            double rotY = strafe * sin + forward * cos;

            forward = rotY;
            strafe = rotX;
        }

        // Calculate shooter field position from robot pose and body offsets
        double robotX = botCurrentPose2D.getX(DistanceUnit.INCH);
        double robotY = botCurrentPose2D.getY(DistanceUnit.INCH);
        double headingRad = botCurrentPose2D.getHeading(AngleUnit.RADIANS);

        double cosHeading = Math.cos(headingRad);
        double sinHeading = Math.sin(headingRad);

        double shooterX = robotX + (shooterOffsetX * cosHeading - shooterOffsetY * sinHeading); ///was a cosHeading - shooterOffsetY
        double shooterY = robotY + (shooterOffsetX * sinHeading + shooterOffsetY * cosHeading);

        selectedCell = chooseCell(
                shooterX,
                shooterY,
                selectedCell
        );

        Pose2D targetCell = cells[selectedCell];

        double currentHeadingDeg = botCurrentPose2D.getHeading(AngleUnit.DEGREES);
        double deltaHeading = wrapDegrees(currentHeadingDeg - lastHeadingDegrees);
        lastHeadingDegrees = currentHeadingDeg;

        double error;

        if (limelight.isCenterValid()) {
            limelightLossTimer.reset();
            lastValidLimelightError = limelight.getTxToCenter();
        } else {
            // Update last valid Limelight reading using Odometry turn delta while tags are lost
            lastValidLimelightError = wrapDegrees(lastValidLimelightError - deltaHeading);
        }

        boolean limelightActive = limelight.isCenterValid() || (limelightLossTimer.seconds() < LIMELIGHT_HOLD_TIME_SEC);
        double limelightError = lastValidLimelightError;

        double pinpointError = wrapDegrees(
                getTargetHeading(shooterX, shooterY, targetCell)
                        - botCurrentPose2D.getHeading(AngleUnit.DEGREES)
        );

        boolean pinpointIsFried = Math.abs(limelightError - pinpointError) > maxAllowedDifferenceDeg;

        if (!limelightActive) {
            error = pinpointError;
        }
        else if (pinpointIsFried) {
            error = -limelightError;
        }
        else {
            error = ((pinpointError - limelightError) / 2);
        }

        targetHeading = error;

        if (ps) {
            lastForward = forward;
            lastStrafe = strafe;

            double headingDiff = Math.abs(error);

            if (headingDiff < HEADING_DEADBAND) {
                turn = 0;
                turnPID.reset();
            }
            else if (headingDiff <= MARGIN_HEADING) {
                // Seamlessly blend Kp from KP_TURN at the margin threshold down to KP_MARGIN near zero,
                // eliminating any abrupt power jump at the boundary.
                double ratio = headingDiff / MARGIN_HEADING;
                double currentKp = KP_MARGIN + (KP_TURN - KP_MARGIN) * ratio;

                turnPID.setPID(currentKp, KI_MARGIN, KD_MARGIN);
                double rawTurn = turnPID.calculate(error);

                // Add small stiction/friction compensation feedforward so the robot doesn't stall near zero error
                double frictionFeedforward = Math.signum(error) * minStictionPower;

                turn = Range.clip(rawTurn + frictionFeedforward, -MAX_MARGIN_POWER, MAX_MARGIN_POWER);
            }
            else {
                turnPID.setPID(KP_TURN, KI_TURN, KD_TURN);
                turn = Range.clip(turnPID.calculate(error), -MAX_TURN_POWER, MAX_TURN_POWER);
            }

            lastTurn = turn;

            FLPower = forward + strafe + turn;
            FRPower = forward - strafe - turn;
            BLPower = forward - strafe + turn;
            BRPower = forward + strafe - turn;
        }
        else {
            lastForward = lastForward + lerp*(forward - lastForward);
            lastStrafe = lastStrafe + lerp * (strafe - lastStrafe);
            lastTurn = lastTurn + lerp * (turn * MANUAL_TURN_SCALE - lastTurn);

            FLPower = lastForward + lastStrafe + lastTurn;
            FRPower = lastForward - lastStrafe - lastTurn;
            BLPower = lastForward - lastStrafe + lastTurn;
            BRPower = lastForward + lastStrafe - lastTurn;
        }

        double max = Math.max(Math.abs(FLPower), Math.max(Math.abs(FRPower),
                Math.max(Math.abs(BLPower), Math.abs(BRPower))));

        if (max > 1.0) {
            FLPower /= max;
            FRPower /= max;
            BLPower /= max;
            BRPower /= max;
        }

        robot.frontLeftMotor.setPower(FLPower);
        robot.frontRightMotor.setPower(FRPower);
        robot.backLeftMotor.setPower(BLPower);
        robot.backRightMotor.setPower(BRPower);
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
        return Math.toDegrees(Math.atan2(dy, dx));
    }

    private double wrapDegrees(double angle) {
        return ((angle + 180) % 360 + 360) % 360 - 180;
    }

    public Pose2D getCurrentPose2D () {
        return botCurrentPose2D;
    }
    public double getTargetError() {
        return targetHeading;
    }

}