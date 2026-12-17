package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Configurable
public class ShooterSubsystem {
    public static double turretOffsetY = 0;
    public static double turretOffsetX  = -1.26;
    public static double goalY1 = 52;
    public static double goalX  = 61;
    public static double goalY2  = 92;
    private DcMotorEx flywheel2 = null;
    private ServoImplEx turretLeft = null;
    private ServoImplEx turretRight = null;
    public static int vel = 0;
    public static double P = 0.005;
    public static double V = 0.000335;
    public static double S = 0.09;
    public static int threshold = 80;
    public static double distance;
    public static double targetAngleDeg;
    public static double angleToGoal;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
        turretLeft = hardwareMap.get(ServoImplEx.class, "leftTurret");
        turretRight = hardwareMap.get(ServoImplEx.class, "rightTurret");

        turretLeft.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turretRight.setPwmRange(new PwmControl.PwmRange(500, 2500));

        flywheel2.setDirection(DcMotor.Direction.FORWARD);
        turretRight.setDirection(Servo.Direction.REVERSE);
        turretLeft.setDirection(Servo.Direction.FORWARD);
    }

    public void setTurretPosition(double pos) {
        turretLeft.setPosition(pos);
        turretRight.setPosition(pos);
    }

    public static double PVSController(double kP, double Kv, double kS, double threshold, double target, double current) {
        double error = target - current;

        if(Math.abs(error) > threshold) {
            return Math.signum(error);
        }

        double output = (Kv * target) + (kP * error) + kS;
        return Math.max(0.0, Math.min(1.0, output));
    }

    public void update() {
    }

    public void alignTurret(double x, double y, double heading) {
        double headingDeg = Math.toDegrees(heading);

        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        double rotX = turretOffsetX * cos - turretOffsetY * sin;
        double rotY = turretOffsetX * sin + turretOffsetY * cos;

        double goalY;

        x += rotX;
        y += rotY;

        if (y < 72) {
            goalY = goalY1;
        } else {
            goalY = goalY2;
        }

        distance = Math.hypot(goalX - x, goalY - y);

        angleToGoal = Math.toDegrees(Math.atan2(goalY - y, goalX - x));

        angleToGoal -= headingDeg;

        while (angleToGoal > 180) {
            angleToGoal -= 360;
        }

        while (angleToGoal < -180) {
            angleToGoal += 360;
        }

        targetAngleDeg = Math.max(0, Math.min(1, (0.505 + (angleToGoal / 355.0))));

        setTurretPosition(targetAngleDeg);
    }

    public void alignVelocity(double x, double y) {
        double goalY;

        if (y < 72) {
            goalY = goalY1;
        } else {
            goalY = goalY2;
        }

        distance = Math.hypot(goalX - x, goalY - y);

        vel = (int) ((-0.023914*Math.pow(distance, 3)) + (3.80595*Math.pow(distance, 2)) - (189.75019*distance) + (5112.63422));

        vel = Math.max(2000, Math.min(2300, vel));

        setVel(vel);
    }

    public void alignVelocityAuto(double x, double y) {
        double goalY;

        if (y < 72) {
            goalY = goalY1;
        } else {
            goalY = goalY2;
        }

        distance = Math.hypot(goalX - x, goalY - y);

        vel = (int) ((-0.023914*Math.pow(distance, 3)) + (3.80595*Math.pow(distance, 2)) - (189.75019*distance) + (5112.63422));

        vel = Math.max(2000, Math.min(2300, vel));

        setVel(vel);
    }

    public double getVel() {
        return flywheel2.getVelocity();
    }
    public double getTarget() {
        return vel;
    }

    public void setVel(int vel) {
        flywheel2.setPower(PVSController(P, V, S, threshold, vel, getVel()));
    }

    public void goalOffsetRight() {
        goalX = goalX + 3;
    }

    public void goalOffsetLeft() {
        goalX = goalX - 3;
    }

    public double GetShooterCurrent() {
        return flywheel2.getCurrent(CurrentUnit.AMPS);
    }

    public double getDistance() {
        return distance;
    }
}