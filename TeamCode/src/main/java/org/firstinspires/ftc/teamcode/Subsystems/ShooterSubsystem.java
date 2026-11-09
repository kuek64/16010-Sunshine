package org.firstinspires.ftc.teamcode.Subsystems;

import static java.lang.Math.atan;

import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

@Configurable
public class ShooterSubsystem {
    public static double turretOffsetY = 0;
    public static double turretOffsetX  = -3;
    public static double fIntercept = 1780;
    public static double goalY1 = 52;
    public static double goalX  = 60;
    public static double goalY2  = 82;
    private DcMotorEx flywheel2 = null;
    private Servo turretLeft = null;
    private Servo turretRight = null;
    private RGBLight light = null;
    public static double fSlope = 6;
    public static int pos = 0;
    public static int vel = 0;
    public static double P = 0.003;
    public static double V = 0.00032;
    public static double S = 0.05;
    public static int threshold = 80;
    public static double timeFlight = 0.8;
    public static double targetAngleDeg;
    public static double angleToGoal;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
        turretLeft = hardwareMap.get(Servo.class, "leftTurret");
        turretRight = hardwareMap.get(Servo.class, "rightTurret");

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

    public void alignTurret(double x, double y, double heading, double xvelocity, double yvelocity, Telemetry telemetry) {

        double headingDeg = Math.toDegrees(heading);

        // Account for turret position relative to robot center
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        double rotX = turretOffsetX * cos - turretOffsetY * sin;
        double rotY = turretOffsetX * sin + turretOffsetY * cos;

        x += rotX;
        y += rotY;

        // Select goal
        double goalY;

        if (y < 72) {
            goalY = goalY1;
        } else {
            goalY = goalY2;
        }

        // Calculate distance to goal
        double distance = Math.hypot(goalX - x, goalY - y);

        // Estimate projectile flight time
        double flightTime = timeFlight;

        // Predict robot position when projectile reaches goal
        double predictedX = x + xvelocity * flightTime;
        double predictedY = y + yvelocity * flightTime;

        // Calculate compensated angle to goal
        angleToGoal = Math.toDegrees(Math.atan2(goalY - predictedY, goalX - predictedX));

        // Convert field angle to robot-relative angle
        angleToGoal -= headingDeg;

        // Keep angle between -180 and +180
        while (angleToGoal > 180) {
            angleToGoal -= 360;
        }

        while (angleToGoal < -180) {
            angleToGoal += 360;
        }

        targetAngleDeg = Math.max(0, Math.min(1, (0.49 + (angleToGoal / 355.0))));

        vel = (int) (fIntercept + (distance * fSlope));

        flywheel2.setPower(PVSController(P, V, S, threshold, vel, getVel()));

        setTurretPosition(targetAngleDeg);
    }



    public double getVel() {
        return flywheel2.getVelocity();
    }
    public double GetShooterCurrent() {
        return flywheel2.getCurrent(CurrentUnit.AMPS);
    }
    public double getPos() {
        return targetAngleDeg;
    }

    public double getAngle() {
        return angleToGoal;
    }

    public void telemetry() {
    }
}