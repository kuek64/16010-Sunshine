package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Configurable
public class IntakeSubsystem {
    public enum IntakeState {
        INTAKE, STOP, REVERSE, TRANSFER
    }
    public IntakeState istate;
    public TransferState tstate;
    public Timer tTimer;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    public static double intakeWaitTime = 0.1;
    public static double gateWaitTime = 0.25;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        tTimer = new Timer();
    }

    public double getCurrent() {
        return intake.getCurrent(CurrentUnit.AMPS);
    }

    public void intakeState() {
        if(istate == IntakeState.INTAKE) {
            intake.setPower(1);
            istate = IntakeState.INTAKE;
        } else if(istate == IntakeState.STOP) {
            intake.setPower(0);
            istate = IntakeState.STOP;
        } else if(istate == IntakeState.REVERSE) {
            intake.setPower(-1);
            istate = IntakeState.REVERSE;
        } else if(istate == IntakeState.TRANSFER) {
            intake.setPower(0.7);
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
    public void kickSequenceTeleOp() {
        if (tState == -1) {
            kickerSeriesStart();
        }
    }

    public void kickerSeriesStart() {
        setKickState(0);
    }

    public void setKickState(int state) {
        tState = state;
        tTimer.resetTimer();
    }

    public void kickSeries() {
        switch (tState) {
            case 0:
                stop();
                setKickState(1);
                break;
            case 1:
                if (tTimer.getElapsedTimeSeconds() > 0) {

                    setKickState(2);
                }
                break;
            case 2:
                if (tTimer.getElapsedTimeSeconds() > setWaitTime) {
                    set();
                    setKickState(3);
                }
                break;
            case 3:
                if (tTimer.getElapsedTimeSeconds() > intakeWaitTime) {
                    intake();
                    setKickState(-1);
                }
                break;
            case -1:
            default:
                break;
        }
    }

    public void update() {
        intakeState();
    }
}
