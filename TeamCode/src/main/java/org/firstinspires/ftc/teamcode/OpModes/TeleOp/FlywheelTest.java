package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;

@Configurable
@TeleOp(name = "Flywheel Test", group = "TeleOp")
public class FlywheelTest extends OpMode {
    public ShooterSubsystem shooter;
    public static int velocity = 0;

    public void init() {
        shooter = new ShooterSubsystem(hardwareMap);

        telemetry.addData("Status", "Initialized");
    }

    public void loop() {
        shooter.update();
        shooter.setVel(velocity);

        telemetry.addData("Shooter Velocity: ", shooter.getVel());
        telemetry.addData("Shooter Target: ", velocity);
    }
}