package org.firstinspires.ftc.teamcode.src.UniversalTools;

import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.shooterRPM0;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.shooterRPM1;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.shooterRPM2;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.shooterRPM3;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.cell1;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.cell2;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.shooterRPM4;
import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.shooterRPM5;

import com.arcrobotics.ftclib.util.LUT;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Optional;

public class PowerCalc {

    private int selectedCell = 0;
    private final double SWITCH_MARGIN = 6.0; //inch

    ///REMEMBER TO CALIBRATE THIS
    private final double distanceOffset = 6.36945837;

    ///Distance Thresholds
    private final double NEAR_EDGE = 35 + distanceOffset;
    private final double NEAR = 37 + distanceOffset;
    private final double MID = 48 + distanceOffset;
    private final double FAR = 54 + distanceOffset;
    private final double FAR_EDGE = 63 + distanceOffset;
    private final double FAR_FAR_EDGE = 78 + distanceOffset;

    private int zone = 0;
    private double robotDistanceToCell;

    private final Pose2D[] cells = {
        cell1,
        cell2
    };

    private final LUT<Integer, Integer> shooterTargetRPM = new LUT<Integer, Integer>() {{
       add(0, shooterRPM0);
       add(1, shooterRPM1);
       add(2, shooterRPM2);
       add(3, shooterRPM3);
       add(4, shooterRPM4);
       add(5, shooterRPM5);
    }};

    public int getRPM(Pose2D robotPose) {
        return getRPM(robotPose, selectedCell);
    }
    private int getRPM(Pose2D robotPose, int current) {
        int closest = current;

        double x = robotPose.getX(DistanceUnit.INCH);
        double y = robotPose.getY(DistanceUnit.INCH);

        double currentDistance = distanceToCell(x, y, cells[current]);
        double bestDistance = currentDistance;

        for (int i = 0; i < cells.length; i++) {
            double distance = distanceToCell(x, y, cells[i]);

            if (distance < bestDistance) {
                bestDistance = distance;
                closest = i;
            }
        }

        int cellIndex;

        if (closest != current && bestDistance + SWITCH_MARGIN < currentDistance) {
            cellIndex = closest;
        }
        else {
            cellIndex = current;
        }

        selectedCell = cellIndex;

        zone = 0;

        robotDistanceToCell = distanceToCell(x, y, cells[cellIndex]);

        if (robotDistanceToCell >= NEAR_EDGE && robotDistanceToCell < NEAR) zone = 1;
        if (robotDistanceToCell >= NEAR && robotDistanceToCell < MID) zone = 2;
        if (robotDistanceToCell >= MID && robotDistanceToCell < FAR) zone = 3;
        if (robotDistanceToCell >= FAR && robotDistanceToCell < FAR_EDGE) zone = 4;
        if (robotDistanceToCell >= FAR_EDGE && robotDistanceToCell < FAR_FAR_EDGE) zone = 5;

        return Optional.ofNullable(shooterTargetRPM.get(zone)).orElse(3000);
    }

    public int getZone() {
        return zone;
    }
    public double getDistance() {
        return robotDistanceToCell;
    }

    private double distanceToCell (double x, double y, Pose2D cell) {
        double dx = cell.getX(DistanceUnit.INCH) - x;
        double dy = cell.getY(DistanceUnit.INCH) - y;

        return Math.hypot(dx, dy);
    }
}