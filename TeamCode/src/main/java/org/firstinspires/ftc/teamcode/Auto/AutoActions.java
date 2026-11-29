package org.firstinspires.ftc.teamcode.Auto;

import org.firstinspires.ftc.teamcode.lib.CommandBase.Action;
import org.firstinspires.ftc.teamcode.src.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.src.Subsystems.TransferSubsystem;

public class AutoActions {
    public static class combinedShootAction implements Action {
        ShooterSubsystem shooter;
        ShooterSubsystem.ShootAction shootAction;
        IntakeSubsystem.ShootIntakeAction intakeAction;
        TransferSubsystem.ShootTransferAction transferAction;
        boolean lastShooterState=false;

        public combinedShootAction(ShooterSubsystem shooter, IntakeSubsystem intake, TransferSubsystem transfer){
            this.shooter=shooter;
            shootAction=shooter.new ShootAction();
            intakeAction=intake.new ShootIntakeAction();
            transferAction=transfer.new ShootTransferAction();
        }

        @Override
        public void init() {
            shootAction.init();
        }

        @Override
        public void loop() {
            shootAction.loop();
            boolean shooterState=shooter.isFlywheelReady();
            if(!lastShooterState && shooterState){
                transferAction.init();
                intakeAction.init();
            }
            if(shooterState){
                transferAction.loop();
                intakeAction.loop();
            }
            if(lastShooterState && !shooterState){
                transferAction.shutdown();
                intakeAction.shutdown();
            }
            lastShooterState=shooterState;
        }

        @Override
        public void shutdown() {
            if(lastShooterState){
                transferAction.shutdown();
                intakeAction.shutdown();
            }
            shootAction.shutdown();
        }
    }
}
