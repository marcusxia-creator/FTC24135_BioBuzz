package org.firstinspires.ftc.teamcode.src.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.src.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig;

import java.util.function.Supplier;


public class ShooterCommand extends CommandBase {
    public enum ShooterMode{
        Velocity_Controlled,
        Time_Controlled
    }
    private final ShooterSubsystem shooterSubsystem;
    private final IntakeSubsystem intakeSubsystem;
    private final TransferSubsystem transferSubsystem;
    private final Supplier <ShooterMode> modeSupplier;
    private final ElapsedTime spoolTimer = new ElapsedTime();
    private ShooterMode activeMode;

    public ShooterCommand(
            ShooterSubsystem shooterSubsystem,
            IntakeSubsystem intakeSubsystem,
            TransferSubsystem transferSubsystem, Supplier<ShooterMode> modeSupplier) {
        this.shooterSubsystem = shooterSubsystem;
        this.intakeSubsystem = intakeSubsystem;
        this.transferSubsystem = transferSubsystem;
        this.modeSupplier = modeSupplier;
        addRequirements(shooterSubsystem, intakeSubsystem, transferSubsystem);
    }

    @Override
    public void initialize() {
        activeMode = modeSupplier.get();
        if (activeMode == null) {
            activeMode = ShooterMode.Velocity_Controlled;
        }
        spoolTimer.reset();
        shooterSubsystem.openPollenGate();
        intakeSubsystem.stop();
        transferSubsystem.stopTransfer();
    }

    @Override
    public void execute() {
        switch (activeMode) {
            case Time_Controlled:
                executeTimeControlled();
                break;
            case Velocity_Controlled:
            default:
                executeVelocityControlled();
                break;
        }
    }

    private void executeVelocityControlled() {
        boolean flywheelValid = shooterSubsystem.runFlywheel(RobotActionConfig.shooterTargetVelocityRPM);
        runFeedWhenReady(flywheelValid && shooterSubsystem.isFlywheelReady());
    }

    private void executeTimeControlled() {
        boolean flywheelValid = shooterSubsystem.runFlywheel(RobotActionConfig.shooterTargetVelocityRPM);
        boolean spoolTimeElapsed = spoolTimer.seconds() >= RobotActionConfig.shooterSpoolUpTimeSeconds;
        runFeedWhenReady(flywheelValid && spoolTimeElapsed);
    }

    private void runFeedWhenReady(boolean ready) {
        if (!ready) {
            intakeSubsystem.stop();
            transferSubsystem.stopTransfer();
            return;
        }

        intakeSubsystem.runShooterIntake();
        transferSubsystem.setTransferTargetRPM(RobotActionConfig.transferTargetRPM);
        if (!transferSubsystem.runTransfer()) {
            intakeSubsystem.stop();
            transferSubsystem.stopTransfer();
        }
    }

    @Override
    public void end(boolean interrupted) {
        intakeSubsystem.stop();
        transferSubsystem.stopTransfer();
        shooterSubsystem.closePollenGate();
        shooterSubsystem.stop();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
