package org.firstinspires.ftc.teamcode.src.Subsystems;

import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.lib.CommandBase.Action;
import org.firstinspires.ftc.teamcode.src.UniversalTools.RobotHardware;

import static org.firstinspires.ftc.teamcode.src.UniversalTools.RobotActionConfig.*;

public class  ShooterSubsystem extends SubsystemBase {
    private boolean shooterOn = false;
    private RobotHardware robot;

    private double rightMotor_ticksPerSecond;
    private double rightMotor_rpmMeasured = Double.NaN;
    private double sampledVoltage = Double.NaN;

    private final PIDFController rightShooterPIDF = new PIDFController(rightShooterKp, rightShooterKi, rightShooterKd, rightShooterKf);

    public ShooterSubsystem(RobotHardware robot) {
        this.robot = robot;
    }

    @Override
    public void periodic() {
        sampleShooterSpeed();
        sampledVoltage = robot.voltageSensor.getVoltage();
    }

    private void sampleShooterSpeed() {
        rightMotor_ticksPerSecond = robot.rightShooterMotor.getVelocity();
        rightMotor_rpmMeasured = Math.abs(ticksPerSecondToRPM(rightMotor_ticksPerSecond));
    }

    public static double rpmToTicksPerSecond(double flywheelRPM) {
        double motorRPM = flywheelRPM / shooterGearRatio;
        return (motorRPM * shooterTicksPerRev) / 60.0;
    }

    /**
     * Converts measured Encoder Ticks Per Second back to Flywheel RPM for telemetry.
     * Flywheel RPM equals encoder ticks per second times sixty divided by ticks per revolution, then multiplied by gear ratio.
     */
    public static double ticksPerSecondToRPM(double ticksPerSecond) {
        double motorRPM = (ticksPerSecond * 60.0) / shooterTicksPerRev;
        return motorRPM * shooterGearRatio;
    }

    public void runFlywheel() {
        shooterOn = true;

        double maxRPMDynamic = maxVelocityRPM * sampledVoltage / REF_VOLTAGE;

        double rightTargetNorm = shooterTargetVelocityRPM / maxRPMDynamic;
        double rightCurrentNorm = (double) rightMotor_rpmMeasured / maxRPMDynamic;

        rightTargetNorm = clamp01(rightTargetNorm);
        rightCurrentNorm = clamp01(rightCurrentNorm);

        ///updatePids();

        double rightOutput = rightShooterPIDF.calculate(rightCurrentNorm, rightTargetNorm);
        robot.rightShooterMotor.setPower(Range.clip(rightOutput, 0.0, 1.0));
    }

    public void shootFlywheel() {
        openPollenGate();
    }

    public void openPollenGate() {
        robot.pollenLimitingServo.setPosition(limiterUpPos);
    }

    public void closePollenGate() {
        robot.pollenLimitingServo.setPosition(limiterDownPos);
    }

    public void increaseTargetRPM() {
        shooterTargetVelocityRPM += 50.0;
    }

    public void decreaseTargetRPM() {
        shooterTargetVelocityRPM = Math.max(0.0, shooterTargetVelocityRPM - 50.0);
    }

    ///Setter
    public double setShooterRPM(double rpm) {
        shooterTargetVelocityRPM = rpm;
        return rpm;
    }
    ///
    /// Getter
    public double getShooterRPM() {
        return getRightShooterCurrentRPM();
    }

    public void getVoltage() {
        sampledVoltage = robot.voltageSensor.getVoltage();
    }
    public double getShooterTicksPerSecond() {
        return rightMotor_ticksPerSecond;
    }

    public double getRightShooterCurrentRPM() {
        return rightMotor_rpmMeasured;
    }

    public double getTargetRPM() {
        return shooterTargetVelocityRPM;
    }

    /** Reports ready as soon as the latest measured flywheel speed reaches its target threshold. */
    public boolean isFlywheelReady() {
        double targetRPM = shooterTargetVelocityRPM;
        return  shooterOn
                && targetRPM > 0.0
                && rightMotor_rpmMeasured >= targetRPM * shooterReadyMinimumTargetFraction;
    }

    public int getShooterEncoderPosition() {
        return robot.rightShooterMotor.getCurrentPosition();
    }

    public boolean isShooterOn() {
        return shooterOn;
    }
    public void runUsingPower (){
        robot.rightShooterMotor.setPower(0.1);
    }

    public double getTargetTicksPerSecond() {
        return rpmToTicksPerSecond(shooterTargetVelocityRPM);
    }

    public double getCurrentShooterRPM() {
        return rightMotor_rpmMeasured;
    }

    public double getShooterVelocity() {
        return rightMotor_ticksPerSecond;
    }
    public void stop() {
        shooterOn = false;
        rightShooterPIDF.reset();
        robot.rightShooterMotor.setPower(0);
        closePollenGate();
    }

    public class spoolFlywheelAction implements Action {
        @Override
        public void loop() {
            periodic();
            runFlywheel();//Constantly run flywheel pid continuously without shooting
        }

        @Override
        public boolean finished() {
            return isFlywheelReady();
        }
    }

    public class ShootAction implements Action {
        @Override
        public void loop() {
            periodic();
            shootFlywheel();//retracts limiter for shooting
        }

        @Override
        public void shutdown() {
            stop();
        }

        @Override
        public boolean finished() {
            return true;
        }
    }

    //Check pid controllers against coeff variables, and updates if needed.
    void updatePids(){
        if(rightShooterPIDF.getP()!=rightShooterKp){
            rightShooterPIDF.setP(rightShooterKp);
        }
        if(rightShooterPIDF.getI()!=rightShooterKi){
            rightShooterPIDF.setI(rightShooterKi);
        }
        if(rightShooterPIDF.getD()!=rightShooterKd){
            rightShooterPIDF.setD(rightShooterKd);
        }
        if(rightShooterPIDF.getF()!=rightShooterKf){
            rightShooterPIDF.setF(rightShooterKf);
        }
    }

    private static double clamp01(double x) {
        if (x < 0) {
            return 0;
        }
        if (x > 1) {
            return 1;
        }
        return x;
    }

}
