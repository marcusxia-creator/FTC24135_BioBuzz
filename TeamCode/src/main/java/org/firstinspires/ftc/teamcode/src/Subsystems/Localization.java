package org.firstinspires.ftc.teamcode.src.Subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

public class Localization extends SubsystemBase {

    private RobotHardware robot;

    public Localization(RobotHardware robot) {
        this.robot = robot;
        CommandScheduler.getInstance().registerSubsystem(this);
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
