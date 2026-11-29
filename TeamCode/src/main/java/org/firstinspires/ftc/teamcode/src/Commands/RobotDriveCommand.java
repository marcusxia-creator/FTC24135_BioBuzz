package org.firstinspires.ftc.teamcode.src.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.src.Subsystems.RobotDriveSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class RobotDriveCommand extends CommandBase {
    private final RobotDriveSubsystem robotDrive;

    private final DoubleSupplier forward;
    private final DoubleSupplier strafe;
    private final DoubleSupplier turn;
    private final BooleanSupplier ps;
    private final BooleanSupplier start;
    private final BooleanSupplier back;

    public RobotDriveCommand(RobotDriveSubsystem robotDrive, DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier turn, BooleanSupplier ps, BooleanSupplier start, BooleanSupplier back) {
        this.robotDrive = robotDrive;
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
        this.ps = ps;
        this.start = start;
        this.back = back;

        addRequirements(robotDrive);
    }
    @Override
    public void end(boolean interrupted) {
        robotDrive.stop();
    }

    @Override
    public void execute() {
        robotDrive.mecanumDrive(
                forward.getAsDouble(),
                strafe.getAsDouble(),
                turn.getAsDouble(),
                ps.getAsBoolean(),
                start.getAsBoolean(),
                back.getAsBoolean()
        );
    }

}