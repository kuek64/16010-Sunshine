package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous(name = "Two Tip", group = "Autonomous")
public class TwoTipAuto extends OpMode {
    public static Follower follower;
    public ShooterSubsystem shooter;
    public IntakeSubsystem intake;

    private Timer pathTimer, opmodeTimer;

    private int pathState;
    private final Pose startPose = new Pose(60, 9.5, Math.toRadians(90));
    private final Pose cornerIntakeSetupPose = new Pose(16, 24, Math.toRadians(270));
    private final Pose cornerIntakePose = new Pose(8, 7, Math.toRadians(270));
    private final Pose flower1SetupPose = new Pose(28, 50, Math.toRadians(180));
    private final Pose flower1Pose = new Pose(19, 52, Math.toRadians(180));
    private final Pose flower2SetUpPose = new Pose(48, 122, Math.toRadians(90));
    private final Pose flower2ScoreSetUpPose = new Pose(54, 100, Math.toRadians(270));
    private final Pose scorePose = new Pose(64, 136, Math.toRadians(270));
    private final Pose flower2Pose = new Pose(54, 132, Math.toRadians(90));
    private final Pose parkPose = new Pose(18, 112, Math.toRadians(0));

    private PathChain flower1SetUpIntake, flower1Intake, flower1Score, flower2SetUpIntake, flower2Intake, flower2Score, cornerIntake, cornerIntakeSetUp, cornerIntakeScore, leave;

    public void buildPaths() {
        flower1SetUpIntake = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, flower2SetUpPose))
                .setConstantHeadingInterpolation(scorePose.getHeading())
                .addPath(new BezierLine(flower2SetUpPose, flower1SetupPose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), flower1SetupPose.getHeading())
                .build();

        flower1Intake = follower.pathBuilder()
                .addPath(new BezierLine(flower1SetupPose, flower1Pose))
                .setLinearHeadingInterpolation(flower1SetupPose.getHeading(), flower1Pose.getHeading())
                .build();

        flower1Score = follower.pathBuilder()
                .addPath(new BezierLine(flower1Pose, scorePose))
                .setLinearHeadingInterpolation(flower1Pose.getHeading(), scorePose.getHeading())
                .build();

        flower2SetUpIntake = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, flower2SetUpPose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), flower2SetUpPose.getHeading())
                .build();

        flower2Intake = follower.pathBuilder()
                .addPath(new BezierLine(flower2SetUpPose, flower2Pose))
                .setLinearHeadingInterpolation(flower2SetUpPose.getHeading(), flower2Pose.getHeading())
                .build();

        flower2Score = follower.pathBuilder()
                .addPath(new BezierLine(flower2Pose, flower2SetUpPose))
                .setLinearHeadingInterpolation(flower2Pose.getHeading(), flower2SetUpPose.getHeading())
                .addPath(new BezierLine(flower2SetUpPose, scorePose))
                .setLinearHeadingInterpolation(flower2SetUpPose.getHeading(), scorePose.getHeading())
                .build();

        cornerIntakeSetUp = follower.pathBuilder()
                .addPath(new BezierLine(startPose, cornerIntakeSetupPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), cornerIntakeSetupPose.getHeading())
                .build();

        cornerIntake = follower.pathBuilder()
                .addPath(new BezierLine(cornerIntakeSetupPose, cornerIntakePose))
                .setLinearHeadingInterpolation(cornerIntakeSetupPose.getHeading(), cornerIntakePose.getHeading())
                .build();

        cornerIntakeScore = follower.pathBuilder()
                .addPath(new BezierLine(cornerIntakePose, flower1SetupPose))
                .setConstantHeadingInterpolation(cornerIntakePose.getHeading())
                .addPath(new BezierLine(flower1SetupPose, scorePose))
                .setConstantHeadingInterpolation(scorePose.getHeading())
                .build();

        leave = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, flower2SetUpPose))
                .setConstantHeadingInterpolation(scorePose.getHeading())
                .addPath(new BezierLine(flower2SetUpPose, parkPose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), parkPose.getHeading())
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                intake.stop();
                setPathState(1);
                break;
            case 1:
                if(pathTimer.getElapsedTimeSeconds() > 1.5) {
                    intake.transferStart();
                    setPathState(99);
                }
                break;
            case 99:
                if(pathTimer.getElapsedTimeSeconds() > 1.5) {
                    intake.intake();
                    follower.setMaxPower(1);
                    follower.followPath(cornerIntakeSetUp,true);
                    setPathState(2);
                }
                break;
            case 2:
                if(pathTimer.getElapsedTimeSeconds() > 1.5) {
                    follower.followPath(cornerIntake,true);
                    setPathState(3);
                }
                break;
            case 3:
                if(pathTimer.getElapsedTimeSeconds() > 1.5) {
                    follower.setMaxPower(1);
                    follower.followPath(cornerIntakeScore);
                    setPathState(4);
                }
                break;
            case 4:
                if(pathTimer.getElapsedTimeSeconds() > 3.5) {
                    intake.transferStart();
                    setPathState(5);
                }
                break;
            case 5:
                if(pathTimer.getElapsedTimeSeconds() > 1) {
                    follower.setMaxPower(1);
                    follower.followPath(flower1SetUpIntake,true);
                    intake.flowerDown();
                    setPathState(98);
                }
                break;
            case 98:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    follower.setMaxPower(1);
                    follower.followPath(flower1Intake,true);
                    setPathState(6);
                }
                break;
            case 6:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    follower.setMaxPower(1);
                    follower.followPath(flower1Score);
                    setPathState(97);
                }
                break;
            case 97:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    intake.transferStart();
                    setPathState(7);
                }
                break;
            case 7:
                if(pathTimer.getElapsedTimeSeconds() > 1) {
                    follower.setMaxPower(1);
                    follower.followPath(flower2SetUpIntake);
                    setPathState(8);
                }
                break;
            case 8:
                if(pathTimer.getElapsedTimeSeconds() > 1) {
                    follower.setMaxPower(1);
                    follower.followPath(flower2Intake);
                    setPathState(9);
                }
                break;
            case 9:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    follower.followPath(flower2Score);
                    setPathState(10);
                }
                break;
            case 10:
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    intake.transferStart();
                    setPathState(11);
                }
                break;
            case 11:
                if(pathTimer.getElapsedTimeSeconds() > 1) {
                    follower.followPath(leave);
                    setPathState(-1);
                }
                break;
        }
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();
        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);
        intake.flowerUp();
    }

    public void init_loop() {
        shooter.update();
        intake.update();
        follower.update();
    }

    @Override
    public void start() {
        pathTimer.resetTimer();
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    public void loop() {
        follower.update();
        shooter.update();
        intake.update();
        autonomousPathUpdate();
        shooter.alignTurret(follower.getPose().getX(), follower.getPose().getY(), follower.getPose().getHeading(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent(), telemetry);
        telemetry.addData("Path State: ", pathState);
        telemetry.addData("X: ", follower.getPose().getX());
        telemetry.addData("Y: ", follower.getPose().getY());
        telemetry.addData("Heading: ", follower.getPose().getHeading());
        telemetry.update();
    }
}
