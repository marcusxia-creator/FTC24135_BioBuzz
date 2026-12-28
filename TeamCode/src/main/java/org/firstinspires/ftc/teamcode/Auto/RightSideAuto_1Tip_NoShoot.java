package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.flower1;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.flower1Shake;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.intakeShakeTime;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.intakeTime;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.parkPoint;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.rightHive;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.rightStartPoint;
import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.shootTime;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.ALL;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.FIRST;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.NONE;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.deg;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.feet;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.metersPerSecond;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.flowerRampUpPos;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.limiterDownPos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.apache.commons.math3.analysis.function.Power;
import org.firstinspires.ftc.teamcode.lib.CommandBase.Action;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionSeries;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.Delay;
import org.firstinspires.ftc.teamcode.lib.CommandBase.ScheduledOpMode;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.IceWaddler;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Scalar;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.NormalizedAngle;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.PathingPoint;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.Position;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Vector;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.linearHP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.linearMP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.maxSpeedMP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.Line;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.holdPos;
import org.firstinspires.ftc.teamcode.src.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.Localization;
import org.firstinspires.ftc.teamcode.src.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.src.UniversalTools.PowerCalc;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@Autonomous(name="1 Tip 1 Shot Right Side Auto",preselectTeleOp="Basic TeleOp")
public class RightSideAuto_1Tip_NoShoot extends ScheduledOpMode {
    RobotHardware robot;
    IceWaddler waddler;

    Action path;

    IntakeSubsystem intake;
    TransferSubsystem transfer;
    ShooterSubsystem shooter;
    Localization localization;

    @Override
    public void init() {
        robot=new RobotHardware(hardwareMap);
        robot.init();

        waddler=new IceWaddler(robot.driveTrain, robot.localizer);
        waddler.init(rightStartPoint,false);

        localization=new Localization(robot);
        intake=new IntakeSubsystem(robot);
        transfer=new TransferSubsystem(robot);
        shooter=new ShooterSubsystem(robot, localization, new PowerCalc());

        //All just inits, like in teleop

        Position park_midPoint=new Position(new Vector(2.7,-3.6,feet),new NormalizedAngle(-90,deg));

        //sofstart ramp servos
        robot.leftFlowerRampServo.setPosition(flowerRampUpPos);
        robot.rightFlowerRampServo.setPosition(flowerRampUpPos);
        robot.pollenLimitingServo.setPosition(limiterDownPos);

        //The path is an action series, which starts at action 1 and moves to the next as soon as the current action is complete

        path=new ActionSeries(
                waddler.new InitPath(new PathingPoint(rightStartPoint)),//This sets the first point in the path

                //move and shoot in left hive
                //This actionParallel moves toward the left hive shooting position while simultaneously spooling up the flywheel. The `FIRST` termination type means that this ActionParellel ends and moves to the next action when the robot reaches the end point and the `motionaction` ends
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(rightHive), new maxSpeedMP(), new linearHP(), new String[]{})),//Drives in a straight line towards the shooting position. This is the terminating action
                        shooter.new spoolFlywheelAction()),//This action spools up the flywheel without shooting
                //Holds robot still until flywheel ready
                new ActionParallel(FIRST,
                        shooter.new spoolFlywheelAction(),
                        waddler.new MotionAction(new holdPos(new String[]{}))
                ),
                //This actionParallel simultaneously runs the shooter while holding the robot still for the defined shootTime. The FIRST termination type means that this action ends when the shooting delay ends
                new ActionParallel(FIRST,
                        new Delay(shootTime),
                        new AutoActions.combinedShootAction(shooter,intake,transfer),
                        waddler.new MotionAction(new holdPos(new String[]{}))),//Holds the robot still

                //Move and intake from the first flower
                //This ActionParallel drives in a straight line towards the first flower, and runs the intake to pre-extend the ramp. The `ALL` termination type means the action ends when all actions are complete
                new ActionParallel(ALL,
                        intake.new flowerIntakeAction(),//Run intake, mostly to drop the ramp
                        waddler.new MotionAction(new Line(new PathingPoint(flower1), new maxSpeedMP(), new linearHP(), new String[]{}))),//Drive toward the flower
                //This action runs the intake while holding the robot still for the defined intakeTime
                new ActionParallel(FIRST,
                        new Delay(intakeTime),
                        intake.new flowerIntakeAction(),
                        transfer.new IntakeTransferAction(),
                        new ActionSeries(
                                new Delay(intakeShakeTime),
                                waddler.new MotionAction(new Line(new PathingPoint(flower1Shake),new linearMP(),new linearHP(),new String[]{})),
                                waddler.new MotionAction(new Line(new PathingPoint(flower1),new linearMP(),new linearHP(),new String[]{})),
                                waddler.new MotionAction(new holdPos(new String[]{}))
                        )
                ),

                //Drive toward right hive and shoot
                //This actionParallel drives toward the shooting position for the right hive, begin to spool the flywheel, and continues to run the intake to keep the ramp down and avoid flipping the robot against the flower
                //The endpoint is defined such that it ends at the start of the next arc, the positions of which will be explained later
                //Note that this is a continuous movement, such that this motion flows into the next arc without stopping, and instead moves at a constant 1m/s when crossing through the endpoint
                //                                                                                                                                               this speed is defined here ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(rightHive), new maxSpeedMP(), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction(),//Continue running the intake. The intake will stop and the ramp will retract at the end of the actionParallel
                        shooter.new spoolFlywheelAction()),
                //This action spools the flywheel while moving in an arc to the shooting position
                //As before, this actionParallel simultaneously runs the shooter while holding the robot still for the shooting duration
                new ActionParallel(FIRST,
                        new Delay(shootTime),
                        new AutoActions.combinedShootAction(shooter,intake,transfer),
                        waddler.new MotionAction(new holdPos(new String[]{}))),
                //Move to park
                waddler.new MotionAction(new Line(new PathingPoint(park_midPoint,new Scalar(1,metersPerSecond)), new maxSpeedMP(), new linearHP(), new String[]{})),
                waddler.new MotionAction(new Line(new PathingPoint(parkPoint), new maxSpeedMP(), new linearHP(), new String[]{}))
        );

        //Register the path into the root action
        rootAction=new ActionParallel(NONE,
                path//,telemetry or smth, if needed
        );
    }
}
