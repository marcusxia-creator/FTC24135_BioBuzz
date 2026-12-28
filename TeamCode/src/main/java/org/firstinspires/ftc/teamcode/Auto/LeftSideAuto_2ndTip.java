package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.arcRadius;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.flower1;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.flower1Shake;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.flower2;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.flower2ApproachSpeed;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.flower2Shake;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.intakeShakeTime;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.intakeTime;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.leftHive;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.leftStartPoint;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.parkPoint;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.post_flower2;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.prep_flower2;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.rightHive;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.rightStartPoint;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.shootTime;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.ALL;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.FIRST;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.NONE;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.deg;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.metersPerSecond;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.s;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.flowerRampUpPos;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.limiterDownPos;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.CommandBase.Action;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionSeries;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.Delay;
import org.firstinspires.ftc.teamcode.lib.CommandBase.ScheduledOpMode;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.IceWaddler;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Scalar;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.PathingPoint;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.Position;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.PositiveAngle;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Vector;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.ArcDirection;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.linearHP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.linearMP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.maxSpeedMP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.FixedArc;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.Line;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.holdPos;
import org.firstinspires.ftc.teamcode.src.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.Localization;
import org.firstinspires.ftc.teamcode.src.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.src.UniversalTools.PowerCalc;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@Autonomous(name="2nd Tip Left Side Auto",preselectTeleOp="Basic TeleOp")
@Config
public class LeftSideAuto_2ndTip extends ScheduledOpMode {
    RobotHardware robot;
    IceWaddler waddler;

    Action path;

    IntakeSubsystem intake;
    TransferSubsystem transfer;
    ShooterSubsystem shooter;
    Localization localization;

    public static Scalar waitTime=new Scalar(12,s);

    @Override
    public void init() {
        robot=new RobotHardware(hardwareMap);
        robot.init();

        waddler=new IceWaddler(robot.driveTrain, robot.localizer);
        waddler.init(leftStartPoint,false);

        localization=new Localization(robot);
        intake=new IntakeSubsystem(robot);
        transfer=new TransferSubsystem(robot);
        shooter=new ShooterSubsystem(robot, localization, new PowerCalc());

        //All just inits, like in teleop

        //sofstart ramp servos
        robot.leftFlowerRampServo.setPosition(flowerRampUpPos);
        robot.rightFlowerRampServo.setPosition(flowerRampUpPos);
        robot.pollenLimitingServo.setPosition(limiterDownPos);

        //The path is an action series, which starts at action 1 and moves to the next as soon as the current action is complete

        path=new ActionSeries(
                waddler.new InitPath(new PathingPoint(leftStartPoint)),//This sets the first point in the path

                new ActionParallel(FIRST,new Delay(waitTime),waddler.new Idle()),

                //Drive toward left hive and shoot
                //This actionParallel drives toward the shooting position for the right hive, begin to spool the flywheel, and continues to run the intake to keep the ramp down and avoid flipping the robot against the flower
                //The endpoint is defined such that it ends at the start of the next arc, the positions of which will be explained later
                //Note that this is a continuous movement, such that this motion flows into the next arc without stopping, and instead moves at a constant 1m/s when crossing through the endpoint
                //                                                                                                                                               this speed is defined here ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(leftHive), new maxSpeedMP(), new linearHP(), new String[]{})),//Drives in a straight line towards the shooting position. This is the terminating action
                        shooter.new spoolFlywheelAction()),//This action spools up the flywheel without shooting

                new ActionParallel(FIRST,
                        shooter.new spoolFlywheelAction(),
                        waddler.new MotionAction(new holdPos(new String[]{}))
                ),

                new ActionParallel(FIRST,
                        new Delay(shootTime),
                        new AutoActions.combinedShootAction(shooter,intake,transfer),
                        waddler.new MotionAction(new holdPos(new String[]{}))),
                //Move and intake from the second flower
                //As before, this action moves toward the flower in a straight line while running the intake to lower the ramp
                waddler.new MotionAction(new Line(new PathingPoint(prep_flower2), new maxSpeedMP(), new linearHP(), new String[]{})),
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(flower2), new maxSpeedMP(flower2ApproachSpeed), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction(),transfer.new IntakeTransferAction()),
                new ActionParallel(FIRST,
                        new Delay(intakeTime),intake.new flowerIntakeAction(),transfer.new IntakeTransferAction(),
                        new ActionSeries(
                                new Delay(intakeShakeTime),
                                waddler.new MotionAction(new Line(new PathingPoint(flower2Shake),new linearMP(),new linearHP(),new String[]{})),
                                waddler.new MotionAction(new Line(new PathingPoint(flower2),new linearMP(),new linearHP(),new String[]{})),
                                waddler.new MotionAction(new holdPos(new String[]{}))
                        )
                ),
                new ActionParallel(ALL,
                        waddler.new MotionAction(new Line(new PathingPoint(post_flower2), new maxSpeedMP(), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction(),
                        shooter.new spoolFlywheelAction()),
                //Move to the right hive shooting pos and shoot
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(leftHive), new maxSpeedMP(), new linearHP(), new String[]{})),
                        shooter.new spoolFlywheelAction(),
                        intake.new flowerIntakeAction()),
                new ActionParallel(FIRST,
                        new Delay(shootTime),
                        new AutoActions.combinedShootAction(shooter,intake,transfer),
                        waddler.new MotionAction(new holdPos(new String[]{}))),

                //Move to park
                waddler.new MotionAction(new Line(new PathingPoint(parkPoint), new maxSpeedMP(), new linearHP(), new String[]{}))
        );

        //Register the path into the root action
        rootAction=new ActionParallel(NONE,
                path//,telemetry or smth, if needed
        );
    }
}
