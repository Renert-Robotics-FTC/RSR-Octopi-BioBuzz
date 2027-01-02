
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

@Autonomous(name = "ThreeTipPath", group = "Pedropathing")
public class ThreeTipPath extends OpMode {

    private final Pose start = new Pose(56, 7, Math.toRadians(90));
    private final Pose point1 = new Pose(12, 47, Math.toRadians(180));
    private final Pose point2 = new Pose(47, 120, Math.toRadians(180));
    private final Pose point3 = new Pose(47, 129, Math.toRadians(90));
    private final Pose point4 = new Pose(47, 120, Math.toRadians(90));
    private final Pose point5 = new Pose(7, 114, Math.toRadians(180));
    private final Pose point6 = new Pose(35, 7, Math.toRadians(180));
    private final Pose point7 = new Pose(7, 7, Math.toRadians(180));
    private final Pose point8 = new Pose(32, 18, Math.toRadians(180));
    private final Pose point9 = new Pose(7, 100, Math.toRadians(0));

    // Subsystems.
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


    private PathChain path1;
    private PathChain path2;
    private PathChain path3;
    private PathChain path4;
    private PathChain path5;
    private PathChain path6;
    private PathChain path7;
    private PathChain path8;
    private PathChain path9;

    private void buildPaths() {

        path1 = follower.pathBuilder()
                .addPath(new BezierLine(start, point1))
                .setConstantHeadingInterpolation(point1.getHeading())
                .build();

        path2 = follower.pathBuilder()
                .addPath(new BezierLine(point1, point2))
                .setConstantHeadingInterpolation(point2.getHeading())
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
                .addPath(new BezierLine(point4, point5))
                .setConstantHeadingInterpolation(point5.getHeading())
                .build();

        path6 = follower.pathBuilder()
                .addPath(new BezierLine(point5, point6))
                .setConstantHeadingInterpolation(point6.getHeading())
                .build();

        path7 = follower.pathBuilder()
                .addPath(new BezierLine(point6, point7))
                .setConstantHeadingInterpolation(point7.getHeading())
                .build();

        path8 = follower.pathBuilder()
                .addPath(new BezierLine(point7, point8))
                .setConstantHeadingInterpolation(point8.getHeading())
                .build();

        path9 = follower.pathBuilder()
                .addPath(new BezierLine(point8, point9))
                .setLinearHeadingInterpolation(
                        point8.getHeading(),
                        point9.getHeading()
                )
                .build();
    }

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        odometry = new Odometry();
        odometry.initializeOdometry(hardwareMap);

        turret = new Turret(hardwareMap, odometry);
        shooter = new Shooter(hardwareMap, odometry);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);

        shooter.setShooterFlag(false);
        intake.setIntakeFlag(true);

        pathTimer = new Timer();
        shooterTimer = new ElapsedTime();

        follower.setStartingPose(start);

        buildPaths();

        telemetry.addLine("ThreeTipPath initialized");
        telemetry.update();
    }

    private void autonomousPathUpdate() {

        switch (pathState) {

            case 0:
                shooter.setShooterFlag(true);
                setPathState(1);
                break;

            case 1:
                if (pathTimer.getElapsedTimeSeconds() >= Constants.SHOOTING_TIME) {
                    shooter.setShooterFlag(false);
                    intake.setFlintakePos(true, false);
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
                    shooter.setShooterFlag(true);
                    setPathState(4);
                }
                break;

            case 4:
                if (pathTimer.getElapsedTimeSeconds() >= Constants.SHOOTING_TIME) {
                    shooter.setShooterFlag(false);
                    follower.followPath(path3, true);
                    setPathState(5);
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    shooter.setShooterFlag(true);
                    setPathState(6);
                }
                break;

            case 6:
                if (pathTimer.getElapsedTimeSeconds() >= Constants.SHOOTING_TIME) {
                    shooter.setShooterFlag(false);

                    follower.followPath(path4, true);
                    setPathState(7);
                }
                break;

            case 7:
                if (!follower.isBusy()) {
                    intake.setFlintakePos(false, false);
                    follower.followPath(path5, true);
                    setPathState(8);
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    follower.followPath(path6, true);
                    setPathState(9);
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    shooter.setShooterFlag(true);
                    setPathState(10);
                }
                break;

            case 10:
                if (pathTimer.getElapsedTimeSeconds() >= Constants.SHOOTING_TIME) {
                    shooter.setShooterFlag(false);

                    follower.followPath(path7, true);
                    setPathState(11);
                }
                break;

            case 11:
                if (!follower.isBusy()) {
                    follower.followPath(path8, true);
                    setPathState(12);
                }
                break;

            case 12:
                if (!follower.isBusy()) {
                    shooter.setShooterFlag(true);
                    setPathState(13);
                }
                break;

            case 13:
                if (pathTimer.getElapsedTimeSeconds() >= Constants.SHOOTING_TIME) {
                    shooter.setShooterFlag(false);

                    follower.followPath(path9, true);
                    setPathState(14);
                }
                break;

            case 14:
                if (!follower.isBusy()) {
                    shooter.setShooterFlag(false);
                    intake.setIntakeFlag(false);
                    setPathState(15);
                }
                break;

            case 15:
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
