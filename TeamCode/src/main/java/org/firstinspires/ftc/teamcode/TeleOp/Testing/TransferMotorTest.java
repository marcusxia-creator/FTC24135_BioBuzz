package org.firstinspires.ftc.teamcode.TeleOp.Testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@TeleOp
public class TransferMotorTest extends OpMode {

    private RobotHardware robot;

    @Override
    public void init() {
        robot = new RobotHardware(hardwareMap);
        robot.init();
    }

    public void loop() {
        robot.transferMotor.setPower(0.5);
    }
}
