package org.firstinspires.ftc.teamcode.src.Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

public class Localization extends SubsystemBase {

    private RobotHardware robot;

    public Localization(RobotHardware robot) {
        this.robot = robot;
    }

    @Override
    public void periodic () {
        robot.odo.update();
    }

    public void setPosition(Pose2D robotPose) {
        robot.odo.setPosition(robotPose);
    }
    public Pose2D getPosition() {
        return robot.odo.getPosition();
    }
}
