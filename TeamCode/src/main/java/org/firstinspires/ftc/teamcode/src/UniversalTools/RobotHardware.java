package org.firstinspires.ftc.teamcode.src.UniversalTools;

import static com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection.*;
import static org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Units.Unit.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotor.*;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Hardware.IWDriveTrain;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Hardware.IWLocalizer;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Hardware.PrebuiltHardware.goBildaOdoComputer;
import org.firstinspires.ftc.teamcode.lib.IceWaddler2.src.Math.Measurement.Scalar;
import org.firstinspires.ftc.teamcode.src.Subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.src.Subsystems.VoltageSubsystem;

public class RobotHardware {
    public DcMotorEx frontLeftMotor;
    public DcMotorEx backLeftMotor;
    public DcMotorEx frontRightMotor;
    public DcMotorEx backRightMotor;

    public GoBildaPinpointDriver odo;

    public VoltageSensor voltageSensor;

    public DcMotorEx intakeMotor;
    public DcMotorEx transferMotor;
    public DcMotorEx rightShooterMotor;
    public Servo leftFlowerRampServo;
    public Servo rightFlowerRampServo;
    public Servo limelightAdjServo;
    public Servo pollenLimitingServo;
    public HardwareMap hardwareMap;

    public IWDriveTrain driveTrain;
    public IWLocalizer localizer;

    public Limelight3A limelight;
    public VoltageSubsystem voltageSubsystem;
    public Servo LED;


    public RobotHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
    }

    public void init() {
        ///Drive
        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "FL_Motor");
        backLeftMotor = hardwareMap.get(DcMotorEx.class, "BL_Motor");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "FR_Motor");
        backRightMotor = hardwareMap.get(DcMotorEx.class, "BR_Motor");

        //Ion think we really need this
        frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        RunMode mode=RunMode.RUN_WITHOUT_ENCODER;
        frontLeftMotor.setMode(mode);
        backLeftMotor.setMode(mode);
        frontRightMotor.setMode(mode);
        backRightMotor.setMode(mode);

        ZeroPowerBehavior zeroPowerBehavior=ZeroPowerBehavior.BRAKE;//for better power teleop handling. I do want to move to a IW veldrive later on tho
        frontLeftMotor.setZeroPowerBehavior(zeroPowerBehavior);
        backLeftMotor.setZeroPowerBehavior(zeroPowerBehavior);
        frontRightMotor.setZeroPowerBehavior(zeroPowerBehavior);
        backRightMotor.setZeroPowerBehavior(zeroPowerBehavior);

        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        voltageSensor=hardwareMap.get(VoltageSensor.class,"Control Hub");
        voltageSubsystem = new VoltageSubsystem(voltageSensor);

        odo=hardwareMap.get(GoBildaPinpointDriver.class,"pinpoint");

        odo.setOffsets(-25, -150, DistanceUnit.MM);

        driveTrain=new DriveTrain(this);
        localizer=new goBildaOdoComputer(
                odo,
                new Scalar(-25,mm),
                new Scalar(-150,mm),//value larp
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD,
                REVERSED,
                REVERSED
        );

        ///Intake
        intakeMotor = hardwareMap.get(DcMotorEx.class, "Intake_Motor");
        intakeMotor.setZeroPowerBehavior(ZeroPowerBehavior.FLOAT);
        intakeMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        transferMotor = hardwareMap.get(DcMotorEx.class, "Transfer_Motor");
        transferMotor.setZeroPowerBehavior(ZeroPowerBehavior.BRAKE);
        transferMotor.setMode(RunMode.RUN_WITHOUT_ENCODER);

        ///Shooter
        rightShooterMotor = hardwareMap.get(DcMotorEx.class, "Right_Shooter_Motor");
        rightShooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        ///Servos
        pollenLimitingServo = hardwareMap.get(Servo.class, "Limit_Servo");
        leftFlowerRampServo = hardwareMap.get(Servo.class, "Left_Flower_Servo");
        rightFlowerRampServo = hardwareMap.get(Servo.class, "Right_Flower_Servo");
        limelightAdjServo = hardwareMap.get(Servo.class, "Limelight_Servo");

        leftFlowerRampServo.setDirection(Servo.Direction.REVERSE);
        limelightAdjServo.setDirection(Servo.Direction.REVERSE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        LED = hardwareMap.get(Servo.class, "LED");
    }
}
