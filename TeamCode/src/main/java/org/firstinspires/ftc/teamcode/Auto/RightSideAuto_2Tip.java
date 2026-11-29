package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.*;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.*;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.*;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.ArcDirection.COUNTERCLOCKWISE;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.flowerRampUpPos;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.limiterDownPos;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.ArcDirection;
import org.firstinspires.ftc.teamcode.src.Subsystems.*;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;
import org.firstinspires.ftc.teamcode.lib.CommandBase.Action;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.*;
import org.firstinspires.ftc.teamcode.lib.CommandBase.ScheduledOpMode;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.IceWaddler;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.*;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.*;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.*;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.*;

@Autonomous(name="2 Tip Right Side Auto",preselectTeleOp="Basic TeleOp")
public class RightSideAuto_2Tip extends ScheduledOpMode {
    RobotHardware robot;
    IceWaddler waddler;

    Action path;

    IntakeSubsystem intake;
    TransferSubsystem transfer;
    ShooterSubsystem shooter;

    @Override
    public void init() {
        robot=new RobotHardware(hardwareMap);
        robot.init();

        waddler=new IceWaddler(robot.driveTrain, robot.localizer);
        waddler.init(rightStartPoint,false);

        intake=new IntakeSubsystem(robot);
        transfer=new TransferSubsystem(robot);
        shooter=new ShooterSubsystem(robot);

        //All just inits, like in teleop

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
                //Holds robot still for 2 seconds to spool flywheel
                new ActionParallel(FIRST,
                        shooter.new spoolFlywheelAction(),
                        waddler.new MotionAction(new holdPos(new String[]{}))
                ),
                //This actionParallel simultaneously runs the shooter while holding the robot still for the defined shootTime. The FIRST termination type means that this action ends when the shooting delay ends
                new ActionParallel(FIRST,
                        new Delay(shootTime),
                        new AutoActions.combinedShootAction(shooter,intake,transfer),
                        waddler.new MotionAction(new holdPos(new String[]{}))),//Holds the robot still

                /* Wall intake usually not needed

                //Drive towards the wall in an arc area to intake
                waddler.new MotionAction(new FixedArc(new Vector(wallIntake.getX(),rightHive.getY()),new PositiveAngle(90,deg),COUNTERCLOCKWISE,new Scalar(0,metersPerSecond),wallIntake.getHeading(),new maxSpeedMP(),new linearHP(),new String[]{})),

                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(wallIntake),new maxSpeedMP(wallIntakeSpeed),new linearHP(), new String[]{})),
                        intake.new wallIntakeAction()),
                //Move back to shootpos
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(rightHive),new maxSpeedMP(),new SCurveHP(),new String[]{})),
                        shooter.new spoolFlywheelAction()),

                //Hold still and shoot
                new ActionParallel(FIRST,
                        new Delay(shootTime),
                        shooter.new ShootAction(),
                        transfer.new ShootTransferAction(),
                        intake.new ShootIntakeAction(),
                        waddler.new MotionAction(new holdPos(new String[]{}))),//Holds the robot still
                 */

                //Move and intake from the first flower
                //This ActionParallel drives in a straight line towards the first flower, and runs the intake to pre-extend the ramp. The `ALL` termination type means the action ends when all actions are complete
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(flower1), new maxSpeedMP(), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction()//Run intake, mostly to drop the ramp
                        ),//Drive toward the flower
                //This action runs the intake while holding the robot still for the defined intakeTime
                new ActionParallel(FIRST,
                        new Delay(intakeTime),intake.new flowerIntakeAction(),transfer.new IntakeTransferAction(),
                        new ActionSeries(
                                new ActionParallel(FIRST,new Delay(intakeShakeTime),waddler.new MotionAction(new holdPos(new String[]{}))),
                                waddler.new MotionAction(new Line(new PathingPoint(flower1Shake),new linearMP(),new linearHP(),new String[]{})),
                                waddler.new MotionAction(new Line(new PathingPoint(flower1),new linearMP(),new linearHP(),new String[]{})),
                                waddler.new MotionAction(new holdPos(new String[]{}))
                        )
                ),//Holds robot still

                //Drive toward left hive and shoot
                //This actionParallel drives toward the shooting position for the right hive, begin to spool the flywheel, and continues to run the intake to keep the ramp down and avoid flipping the robot against the flower
                //The endpoint is defined such that it ends at the start of the next arc, the positions of which will be explained later
                //Note that this is a continuous movement, such that this motion flows into the next arc without stopping, and instead moves at a constant 1m/s when crossing through the endpoint
                //                                                                                                                                               this speed is defined here ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄ ⌄
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(new Position(new Vector(leftHive.getX().add(arcRadius), leftHive.getY().sub(arcRadius)),leftHive.getHeading()),new Scalar(1,metersPerSecond)), new maxSpeedMP(), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction(),//Continue running the intake. The intake will stop and the ramp will retract at the end of the actionParallel
                        shooter.new spoolFlywheelAction()),
                //This action spools the flywheel while moving in an arc to the shooting position
                //the radius for the arc is defined above as `arcRadius`. It covers an angle of 90°, and ends at the right hive shooting pos. It should flow pretty smoothly from the last movement. Note that FixedArcs are defined by the center and angle of sweep. The movement is also restricted to a max speed of 1m/s
                new ActionParallel(ALL,shooter.new spoolFlywheelAction(),
                        waddler.new MotionAction(new FixedArc(new Vector(leftHive.getX().add(arcRadius),leftHive.getY()),new PositiveAngle(90,deg), ArcDirection.CLOCKWISE,new Scalar(0,metersPerSecond),leftHive.getHeading(), new maxSpeedMP(new Scalar(1,metersPerSecond)), new linearHP(), new String[]{}))),
                //As before, this actionParallel simultaneously runs the shooter while holding the robot still for the shooting duration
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
                        new Delay(intakeTime),
                        intake.new flowerIntakeAction(),
                        transfer.new IntakeTransferAction(),
                        new ActionSeries(
                                new ActionParallel(FIRST,new Delay(intakeShakeTime),waddler.new MotionAction(new holdPos(new String[]{}))),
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
