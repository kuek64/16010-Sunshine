package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Configurable
public class IntakeSubsystem {
    public enum IntakeState {
        INTAKE, STOP, REVERSE, TRANSFER
    }
    public IntakeState istate;
    public Timer tTimer;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private Servo gate;
    private Servo flower;
    private Servo light;
    private DistanceSensor dsensor;
    private int tState = -1;
    public static double transferWaitTime = 1;
    public static double gateWaitTime = 0.2;
    public static double gateOpen = 0.36;
    public static double gateClosed = 0.53;
    public static double intakePower = 0.5;
    public static double transferPower = 0.5;
    public static double flower_Up = 0.85;
    public static double flower_Down = 0.63;
    public static double distanceThreshold = 5;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        light = hardwareMap.get(Servo.class, "light");
        dsensor = hardwareMap.get(DistanceSensor.class, "sensor");

        gate = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        tTimer = new Timer();
    }

    public double GetIntCurrent() {
        return intake.getCurrent(CurrentUnit.AMPS);
    }

    public double GetTransferCurrent() {
        return transfer.getCurrent(CurrentUnit.AMPS);
    }

    public void intakeState() {
        if(istate == IntakeState.INTAKE) {
            intake.setPower(1);
            transfer.setPower(0);
            istate = IntakeState.INTAKE;
        } else if(istate == IntakeState.STOP) {
            intake.setPower(0);
            transfer.setPower(0);
            istate = IntakeState.STOP;
        } else if(istate == IntakeState.REVERSE) {
            intake.setPower(-1);
            transfer.setPower(-1);
            istate = IntakeState.REVERSE;
        } else if(istate == IntakeState.TRANSFER) {
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
            istate = IntakeState.TRANSFER;
        }
    }

    public void switchIntake() {
        if(istate == IntakeState.INTAKE) {
            stop();
            istate = IntakeState.STOP;
        } else if(istate == IntakeState.STOP) {
            intake();
            istate = IntakeState.INTAKE;
        } else {
            intake();
            istate = IntakeState.INTAKE;
        }
    }
    public double getIntCurrent() {
        return intake.getCurrent(CurrentUnit.AMPS);

    }

    public void intakeDetect() {
        if(dsensor.getDistance(DistanceUnit.CM) < distanceThreshold) {
            light.setPosition(0.5);
        } else {
            light.setPosition(0.279);
        }
    }

    public void setIntakeState(IntakeState state) {
        istate = state;
    }

    public void intake() {
        setIntakeState(IntakeState.INTAKE);
    }

    public void stop() {
        setIntakeState(IntakeState.STOP);
    }

    public void reverse() {
        setIntakeState(IntakeState.REVERSE);
    }

    public void transfer() {
        setIntakeState(IntakeState.TRANSFER);
    }
    public void flowerDown() {
        flower.setPosition(flower_Down);
    }

    public void flowerUp() {
        flower.setPosition(flower_Up);
    }
    public void transferStart() {
        setTransferState(0);
    }

    public void setTransferState(int state) {
        tState = state;
        tTimer.resetTimer();
    }

    public void transferSeries() {
        switch (tState) {
            case 0:
                stop();
                gate.setPosition(gateOpen);
                setTransferState(1);
                break;
            case 1:
                if (tTimer.getElapsedTimeSeconds() > gateWaitTime) {
                    transfer();
                    setTransferState(2);
                }
                break;
            case 2:
                if (tTimer.getElapsedTimeSeconds() > transferWaitTime) {
                    intake();
                    gate.setPosition(gateClosed);
                    setTransferState(-1);
                }
                break;
            case -1:
            default:
                break;
        }
    }

    public void update() {
        intakeState();
        transferSeries();
        intakeDetect();

    }
}
