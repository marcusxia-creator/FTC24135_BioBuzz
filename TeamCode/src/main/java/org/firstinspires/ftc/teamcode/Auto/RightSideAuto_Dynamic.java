package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.Auto.AutoPathingConfig.*;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.ALL;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.ANY;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.FIRST;
import static org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel.TERMINATIONTYPE.NONE;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.IWConfig.maxSpeed;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.deg;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.feet;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.metersPerSecond;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.s;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.ArcDirection.COUNTERCLOCKWISE;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.flowerRampUpPos;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.limiterDownPos;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.lib.CommandBase.Action;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionParallel;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionSeries;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ActionSwitchOnInit;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.ConditionalStandby;
import org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions.Delay;
import org.firstinspires.ftc.teamcode.lib.CommandBase.ScheduledOpMode;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.IceWaddler;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Scalar;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.NormalizedAngle;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.PathingPoint;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.Position;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.PositiveAngle;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Vector;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.ArcDirection;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.SCurveHP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.linearHP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltMotionProfiles.maxSpeedMP;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.FixedArc;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.Line;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Pathing.PrebuiltPathingElements.holdPos;
import org.firstinspires.ftc.teamcode.src.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.LimelightSubSystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.src.UniversalTools.Alliance;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

@Autonomous(name="Dynamic Right Side Auto",preselectTeleOp="Basic TeleOp")
public class RightSideAuto_Dynamic extends ScheduledOpMode {
    RobotHardware robot;
    IceWaddler waddler;

    Action path;

    IntakeSubsystem intake;
    TransferSubsystem transfer;
    ShooterSubsystem shooter;
    LimelightSubSystem limelight;

    @Override
    public void init() {
        robot=new RobotHardware(hardwareMap);
        robot.init();

        waddler=new IceWaddler(robot.driveTrain, robot.localizer);
        waddler.init(rightStartPoint,false);

        intake=new IntakeSubsystem(robot);
        transfer=new TransferSubsystem(robot);
        shooter=new ShooterSubsystem(robot);
        limelight=new LimelightSubSystem(robot);
        limelight.init(Alliance.BLUE);

        //All just inits, like in teleop

        //softstart ramp servos
        robot.leftFlowerRampServo.setPosition(flowerRampUpPos);
        robot.rightFlowerRampServo.setPosition(flowerRampUpPos);
        robot.pollenLimitingServo.setPosition(limiterDownPos);limelight.isTipped(percentYield);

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
                        shooter.new ShootAction(),
                        transfer.new ShootTransferAction(),
                        intake.new ShootIntakeAction(),
                        waddler.new MotionAction(new holdPos(new String[]{}))),//Holds the robot still

                //Move and intake from the first flower
                //This ActionParallel drives in a straight line towards the first flower, and runs the intake to pre-extend the ramp. The `ALL` termination type means the action ends when all actions are complete
                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(flower1), new maxSpeedMP(), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction()//Run intake, mostly to drop the ramp
                ),//Drive toward the flower
                //This action runs the intake while holding the robot still for the defined intakeTime
                new ActionParallel(FIRST,
                        new Delay(intakeTime),intake.new flowerIntakeAction(),transfer.new IntakeTransferAction(),
                        waddler.new MotionAction(new holdPos(new String[]{}))),//Holds robot still

                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(rightHive), new maxSpeedMP(), new linearHP(), new String[]{})),//Drives in a straight line towards the shooting position. This is the terminating action
                        intake.new flowerIntakeAction(),
                        shooter.new spoolFlywheelAction()),//This action spools up the flywheel without shooting

                new ActionParallel(FIRST,
                        new ActionParallel(ANY,new ConditionalStandby(()->limelight.isTipped(percentYield)),new Delay(tipDetectionTime)),
                        waddler.new MotionAction(new holdPos(new String[]{}))),

                new ActionSwitchOnInit(()->limelight.isTipped(percentYield)?0:1,
                        new ActionSeries(//If cell did not tip
                                new ActionParallel(FIRST,
                                        new Delay(shootTime),
                                        shooter.new ShootAction(),
                                        transfer.new ShootTransferAction(),
                                        intake.new ShootIntakeAction(),
                                        waddler.new MotionAction(new holdPos(new String[]{}))),//Holds the robot still
                                waddler.new MotionAction(new Line(new PathingPoint(new Position(leftHive.getLinPos(),flower2.getAngPos()),maxSpeed),new maxSpeedMP(),new linearHP(),new String[]{}))
                        ),
                        new ActionSeries(//if cell did tip
                                new ActionParallel(FIRST,
                                        waddler.new MotionAction(new Line(new PathingPoint(leftHive),new maxSpeedMP(),new linearHP(),new String[]{})),
                                        shooter.new spoolFlywheelAction()
                                ),
                                new ActionParallel(FIRST,
                                        new Delay(shootTime),
                                        shooter.new ShootAction(),
                                        transfer.new ShootTransferAction(),
                                        intake.new ShootIntakeAction(),
                                        waddler.new MotionAction(new holdPos(new String[]{}))),//Holds the robot still
                                waddler.new MotionAction(new Line(new PathingPoint(prep_flower2), new maxSpeedMP(), new linearHP(), new String[]{}))
                        )
                ),

                //Move and intake from the second flower
                //As before, this action moves toward the flower in a straight line while running the intake to lower the ramp

                new ActionParallel(FIRST,
                        waddler.new MotionAction(new Line(new PathingPoint(flower2), new maxSpeedMP(), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction(),transfer.new IntakeTransferAction()),
                new ActionParallel(FIRST,
                        new Delay(intakeTime),intake.new flowerIntakeAction(),
                        waddler.new MotionAction(new holdPos(new String[]{}))),
                new ActionParallel(ALL,
                        waddler.new MotionAction(new Line(new PathingPoint(post_flower2), new maxSpeedMP(), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction(),
                        shooter.new spoolFlywheelAction()),
                //Move to the right hive shooting pos and shoot
                new ActionParallel(ALL,
                        shooter.new spoolFlywheelAction(),
                        waddler.new MotionAction(new Line(new PathingPoint(leftHive), new maxSpeedMP(), new linearHP(), new String[]{})),
                        intake.new flowerIntakeAction()),
                new ActionParallel(FIRST,
                        new Delay(shootTime),
                        shooter.new ShootAction(),
                        transfer.new ShootTransferAction(),
                        intake.new ShootIntakeAction(),
                        waddler.new MotionAction(new holdPos(new String[]{}))),

                //Move to park
                waddler.new MotionAction(new Line(new PathingPoint(parkPoint), new maxSpeedMP(), new linearHP(), new String[]{}))
        );

        //Register the path into the root action
        rootAction=new ActionParallel(NONE,()->limelight.run(),
                path//,telemetry or smth, if needed
        );
    }
}
