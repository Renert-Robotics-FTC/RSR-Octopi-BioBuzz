package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import com.pedropathing.follower.Follower;

import com.pedropathing.util.Timer;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shooter;
import org.firstinspires.ftc.teamcode.Transfer;
import org.firstinspires.ftc.teamcode.Odometry;
import org.firstinspires.ftc.teamcode.Turret;

@Autonomous(name = "Simple Path Auto", group = "Pedropathing")
public class SimplePathAuto extends OpMode {


    // Define poses.
    private final Pose start = new Pose(56, 8, Math.toRadians(90));
    private final Pose path1End = new Pose(56, 36, Math.toRadians(90));

    private final Pose point2Start = new Pose(56, 36, Math.toRadians(90));
    private final Pose point2 = new Pose(40, 7, Math.toRadians(180));
    private final Pose point3 = new Pose(7, 7, Math.toRadians(180));
    private final Pose point4 = new Pose(45, 7, Math.toRadians(180));

    private final Pose point5Start = new Pose(45, 7, Math.toRadians(180));
    private final Pose point5 = new Pose(11, 70, Math.toRadians(0));
    private final Pose point6 = new Pose(11, 95, Math.toRadians(0));

    private Shooter shooter;
    private Intake intake;
    private Transfer transfer;
    private Odometry odometry;
    private Turret turret;

    private Follower follower;
    private Timer pathTimer;
    private ElapsedTime shooterTimer;

    private double lastTime = 0;
    private int pathState = 0;

    // Store the six paths.
    private PathChain path1;
    private PathChain path2;
    private PathChain path3;
    private PathChain path4;
    private PathChain path5;
    private PathChain path6;
    // Build paths.
    private void buildPaths() {

        path1 = follower.pathBuilder()
                .addPath(new BezierLine(start, path1End))
                .setConstantHeadingInterpolation(path1End.getHeading())
                .build();

        path2 = follower.pathBuilder()
                .addPath(new BezierLine(point2Start, point2))
                .setLinearHeadingInterpolation(point2Start.getHeading(), point2.getHeading())
                .build();

        path3 = follower.pathBuilder()
                .addPath(new BezierLine(point2, point3))
                .setConstantHeadingInterpolation(point3.getHeading())
                .build();

        path4 = follower.pathBuilder()
                .addPath(new BezierLine(point3, point4))
                .setConstantHeadingInterpolation(point4.getHeading())
                .build();

        path5 = follower.pathBuilder()
                .addPath(new BezierLine(point5Start, point5))
                .setLinearHeadingInterpolation(point5Start.getHeading(), point5.getHeading())
                .build();

        path6 = follower.pathBuilder()
                .addPath(new BezierLine(point5, point6))
                .setConstantHeadingInterpolation(point6.getHeading())
                .build();
    }

    @Override
    public void init() {

        // Initialize follower.
        follower = Constants.createFollower(hardwareMap);

        // Initialize odometry.
        odometry = new Odometry();
        odometry.initializeOdometry(hardwareMap);

        // Initialize turret.
        turret = new Turret(hardwareMap, odometry);

        // Initialize shooter, intake, and transfer.
        shooter = new Shooter(hardwareMap, odometry);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);

        // Set starting flags.
        shooter.setShooterFlag(false);
        intake.setIntakeFlag(true);

        // Initialize timers.
        pathTimer = new Timer();
        shooterTimer = new ElapsedTime();

        // Set starting position.
        follower.setStartingPose(start);
        buildPaths();

        telemetry.addLine("SimplePathAuto initialized");
        telemetry.update();
    }

    private void autonomousPathUpdate() {

        switch (pathState) {

            case 0:
                // Wait 3 seconds before the first shot.
                if (pathTimer.getElapsedTimeSeconds() >= 3.0) {
                    shooter.setShooterFlag(true);
                    setPathState(1);
                }
                break;

            case 1:
                // Shoot for the configured amount of time.
                if (pathTimer.getElapsedTimeSeconds() >= Constants.SHOOTING_TIME) {
                    shooter.setShooterFlag(false);
                    follower.followPath(path1, true);
                    setPathState(2);
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    follower.followPath(path2, true);
                    setPathState(3);
                }
                break;

            case 3:
                if (!follower.isBusy()) {
                    follower.followPath(path3, true);
                    setPathState(4);
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    follower.followPath(path4, true);
                    setPathState(5);
                }
                break;

            case 5:
                // Start the second shooting sequence.
                if (!follower.isBusy()) {
                    shooter.setShooterFlag(true);
                    setPathState(6);
                }
                break;

            case 6:
                if (pathTimer.getElapsedTimeSeconds() >= Constants.SHOOTING_TIME) {
                    shooter.setShooterFlag(false);
                    follower.followPath(path5, true);
                    setPathState(7);
                }
                break;

            case 7:
                if (!follower.isBusy()) {
                    follower.followPath(path6, true);
                    setPathState(8);
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    shooter.setShooterFlag(false);
                    intake.setIntakeFlag(false);
                    setPathState(9);
                }
                break;

            case 9:
                // Autonomous finished.
                break;
        }
    }

    @Override
    public void start() {

        shooterTimer.reset();
        lastTime = 0;

        shooter.setShooterFlag(false);
        intake.setIntakeFlag(true);

        setPathState(0);
    }

    // Add this method here!
    private void setPathState(int state) {
        pathState = state;
        pathTimer.resetTimer();
    }

    @Override
    public void loop() {

        double currentTime = shooterTimer.milliseconds();
        double dTime = currentTime - lastTime;
        lastTime = currentTime;

        shooter.updatePower(dTime);
        intake.updatePower();

        transfer.updatePower(
                shooter.getShooterFlag() || intake.getIntakeFlag(),
                false
        );

        odometry.updateOdometry();
        turret.updateTurret();

        follower.update();
        autonomousPathUpdate();

    }
}