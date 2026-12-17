package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp (name = "Dual", group = "TeleOp")
public class DualDrive extends OpMode {
    public ShooterSubsystem shooter;
    public IntakeSubsystem intake;
    public static Follower follower;
    public static Pose resetPose = new Pose(38.5,72, Math.toRadians(0));
    public static double vel;
    private PathChain pathChain;
    private TelemetryManager teleM;
    private boolean robotCentric = true;
    public static double speed = 1;

    public void init() {
        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);

        telemetry.addData("Status", "Initialized");
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(18, 112, 0));
        follower.update();

        teleM = PanelsTelemetry.INSTANCE.getTelemetry();

        pathChain = follower.pathBuilder() //Lazy Curve Generation
                .addPath(new Path(new BezierLine(follower::getPose, new Pose(45, 98,0))))
                .setHeadingInterpolation(HeadingInterpolator.linearFromPoint(follower::getHeading, Math.toRadians(45), 0.8))
                .build();

        intake.flowerUp();
    }

    public void start() {
        follower.startTeleopDrive();
    }

    public void loop() {
        follower.update();
        shooter.update();
        intake.update();

        follower.setTeleOpDrive(-gamepad1.left_stick_y*speed, -gamepad1.left_stick_x*speed, -gamepad1.right_stick_x*0.5*speed, robotCentric);
        shooter.alignVelocity(follower.getPose().getX(), follower.getPose().getY());

        vel = shooter.getVel();

        if(gamepad1.yWasPressed()) {
            robotCentric = !robotCentric;
        }

        if(intake.isTransferActive()) {
            shooter.alignTurret(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading());
        } else {
            shooter.alignTurret(62, 9, Math.toRadians(90));
        }

        if(gamepad1.leftBumperWasPressed()) {
            speed = 0.5;
        } else if(gamepad1.rightBumperWasPressed()) {
            speed = 1;
        }

        if(gamepad2.dpadUpWasPressed()) {
            intake.flowerUp();
        } else if(gamepad2.dpadDownWasPressed()) {
            intake.flowerDown();
        }

        if(gamepad2.rightBumperWasPressed()) {
            shooter.goalOffsetRight();
        }

        if(gamepad2.leftBumperWasPressed()) {
            shooter.goalOffsetLeft();
        }

        if(intake.getDistance() < 5) {
            gamepad1.setLedColor(0, 1, 0, 100);
        } else if(gamepad1.right_trigger > 0.05) {
            gamepad1.setLedColor(0, 0, 1, 1100);
        } else {
            gamepad1.setLedColor(1, 0, 1, 100);
        }

        if(gamepad1.xWasPressed()) {
            intake.switchIntake();
        }

        if(gamepad1.bWasPressed()) {
            intake.reverse();
        }

        if(gamepad1.right_trigger > 0.05) {
            intake.transferStart();

        }

        if(gamepad1.right_stick_button) {
            follower.setPose(resetPose);
        }

        telemetry.addData("X: ", follower.getPose().getX());
        telemetry.addData("Y: ", follower.getPose().getY());
        telemetry.addData("Heading: ", follower.getPose().getHeading());
        telemetry.update();
        teleM.update(telemetry);
    }
}