package org.firstinspires.ftc.teamcode.Subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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
    public static double goalX  = 62;
    public static double goalY2  = 92;
    private DcMotorEx flywheel2 = null;
    private ServoImplEx turretLeft = null;
    private ServoImplEx turretRight = null;
    public static int vel = 0;
    public static double P = 0.0025;
    public static double V = 0.00034;
    public static double S = 0.05;
    public static int threshold = 300;
    public static double distance;
    public static double targetAngleDeg;
    public static double angleToGoal;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
        turretLeft = hardwareMap.get(ServoImplEx.class, "leftTurret");
        turretRight = hardwareMap.get(ServoImplEx.class, "rightTurret");

        turretLeft.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turretRight.setPwmRange(new PwmControl.PwmRange(500, 2500));

        flywheel2.setDirection(DcMotor.Direction.REVERSE);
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

        vel = (int) (0.000626653*Math.pow(distance, 4) - 0.144837*Math.pow(distance, 3) + 12.47127*Math.pow(distance, 2) - 463.34524*distance + 8356.66634);

        flywheel2.setPower(PVSController(P, V, S, threshold, vel, getVel()));

        setTurretPosition(targetAngleDeg);
    }

    public double getVel() {
        return flywheel2.getVelocity();
    }
    public double getTarget() {
        return vel;
    }

    public double GetShooterCurrent() {
        return flywheel2.getCurrent(CurrentUnit.AMPS);
    }

    public double getDistance() {
        return distance;
    }
}