package org.firstinspires.ftc.teamcode.TeleOp.Testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.src.Subsystems.LimelightFastAutoCenter;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@TeleOp
public class LimelightAutoAim extends OpMode {

    private LimelightFastAutoCenter limelight;
    private RobotHardware robot;

    @Override
    public void init() {
        robot = new RobotHardware(hardwareMap);
        robot.init();

        limelight = new LimelightFastAutoCenter(robot);
        limelight.init(true);
    }

    @Override
    public void loop() {
        limelight.run();

        telemetry.addData("isCenterValid", limelight.isCenterValid());
        telemetry.addData("txToCenter", limelight.getTxToCenter());
        telemetry.addData("rawTx", limelight.getRawTx());
        telemetry.addData("distanceInches", limelight.getDistanceToCenterInches());
        telemetry.addData("tagsDetected", limelight.getTagDetected());
        telemetry.update();
    }
}
