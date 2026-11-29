package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.*;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Scalar;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.NormalizedAngle;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.SpecialMeasurements.Position;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Vector;

@Config
public class AutoPathingConfig {
    public static Scalar wallDistance=new Scalar(5.2,feet);//The distance from the centerline when the robot starts against the wall
    public static Scalar shootDistance=new Scalar(4.55,feet);//The distance from the centerline at which the robot should shoot
    public static Scalar flowerDistance=new Scalar(4.65,feet);//The distance from the centerline at which the robot should intake from flowers. A larger value means closer to the wall
    public static Scalar flowerShakeOffset=new Scalar(6,in);


    //Pathing Positions. All positions are in x,y, as on a graph, and headings are clockwise from vertical
    public static final Position rightStartPoint=new Position(new Vector(wallDistance,new Scalar(-1.40,feet)),new NormalizedAngle(-90,deg));//Position at which the robot starts for a right side auto
    public static final Position leftStartPoint=new Position(new Vector(wallDistance.multiply(-1),new Scalar(-1.40,feet)),new NormalizedAngle(90,deg));//Position at which the robot starts for a left side auto. This is a placeholder, and has to be retuned to take into account the flower
    public static final Position rightHive=new Position(new Vector(shootDistance,new Scalar(-1.5,feet)),new NormalizedAngle(-90,deg));   //The position that the robot goes to to shoot into the right hive. This is the usually first hive that the robot visits
    public static final Position leftHive=new Position(new Vector(shootDistance.multiply(-1),new Scalar(-1,feet)),new NormalizedAngle(90,deg));  //The position that the robot goes to to shoot into the left hive.
    public static final Position wallIntake=new Position(new Vector(5.15,-5.1,feet),new NormalizedAngle(-180,deg));//The position that the robot goes to intake from the wall
    public static final Position flower1=new Position(new Vector(new Scalar(2,feet),flowerDistance.multiply(-1)),new NormalizedAngle(180,deg));  //The position that the robot goes to intake from the first flower. This is on the alliance side wall
    public static final Position flower1Shake=new Position(new Vector(flower1.getX(),flower1.getY().add(flowerShakeOffset)),flower1.getAngPos());
    public static final Position prep_flower2=new Position(new Vector(-3,-2,feet),new NormalizedAngle(-90,deg));
    public static final Position flower2=new Position(new Vector(flowerDistance.multiply(-1),new Scalar(-2,feet)),new NormalizedAngle(-90,deg)); //The position that the robot goes to intake from the second flower. This is the flower closest to the right hive.
    public static final Position flower2Shake=new Position(new Vector(flower2.getX().add(flowerShakeOffset),flower2.getY()),flower2.getAngPos());
    public static final Position post_flower2=new Position(new Vector(-3,-2,feet),new NormalizedAngle(-90,deg));
    public static final Position parkPoint=new Position(new Vector(-3.5,-4.6,feet),new NormalizedAngle(-90,deg));//This is the position at which the robot parks at the end of auto

    public static Scalar arcRadius=new Scalar(2.5,feet);//The radius of the arc that the robot drives when moving across the field to shoot at the right hive for the first time

    //Timings
    public static Scalar shootTime=new Scalar(4,s);//Amount of time needed to consistently shoot all four pollen
    public static Scalar intakeTime=new Scalar(2,s);//Amount of time to consistently intake all four pollen from flower
    public static Scalar intakeShakeTime=new Scalar(0.5,s);
    public static Scalar tipDetectionTime=new Scalar(0.5,s);//Amount of time to wait for tip detection

    public static Scalar wallIntakeSpeed=new Scalar(1,metersPerSecond);
    public static Scalar flower2ApproachSpeed=new Scalar(0.8,metersPerSecond);

    public static double percentYield=50;
}
