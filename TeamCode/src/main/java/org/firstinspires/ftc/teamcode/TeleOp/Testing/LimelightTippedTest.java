package org.firstinspires.ftc.teamcode.TeleOp.Testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.robot.Robot;

import org.firstinspires.ftc.teamcode.src.Subsystems.LimelightSubSystem;
import org.firstinspires.ftc.teamcode.src.UniversalTools.Alliance;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@TeleOp
public class LimelightTippedTest extends OpMode {

    private RobotHardware robot;
    private LimelightSubSystem limelight;

    @Override
    public void init() {
        robot = new RobotHardware(hardwareMap);
        robot.init();

        limelight = new LimelightSubSystem(robot);
        limelight.init(Alliance.BLUE);
    }

    @Override
    public void loop() {
        limelight.run();
        telemetry.addData("isTipped", limelight.isTipped(50));
        telemetry.update();
    }
}
