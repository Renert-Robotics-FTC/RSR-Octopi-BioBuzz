package org.firstinspires.ftc.teamcode;
//imports
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Octoray Teleop")
public class Teleop extends LinearOpMode{


    @Override
    public void runOpMode(){
        Odometry odometry = new Odometry();
        odometry.initializeOdometry(hardwareMap);

        DriveSubsystem driveSubsystem = new DriveSubsystem(hardwareMap, odometry);

        Turret turret=new Turret(hardwareMap, odometry);
        Shooter shooter=new Shooter(hardwareMap, odometry);
        Intake intake =new Intake(hardwareMap);
        Transfer transfer=new Transfer(hardwareMap);
        BeamBreakSensor sensor=new BeamBreakSensor(hardwareMap);

        double lastError=0;


        telemetry.addLine("Ready!");
        telemetry.update();

        waitForStart();

        Timer.resetTimer();

        while (opModeIsActive()) {
            odometry.updateOdometry();
            double strafe = gamepad1.left_stick_x;
            double forward = -gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;
            double heading;

            driveSubsystem.drive(forward, strafe, turn);

            /*if (gamepad1.right_bumper) {
                if (shooter.getShooterFlag()==flse) {
                    shooter.setShooterFlag(true);
                }else{shooter.setShooterFlag(false);}
            }*/

            /*if (gamepad1.b) {
                if (intake.getIntakeFlag()==true) {
                    intake.setIntakeFlag(false);
                }else {
                    intake.setIntakeFlag(true);
                }
            }*/

            Timer.updateTimes();
            turret.updateTurret();
            shooter.setShooterFlag(gamepad1.b || gamepad1.right_trigger_pressed || gamepad1.x);
            intake.setIntakeFlag(gamepad1.left_trigger_pressed || shooter.getShooterFlag());
            intake.setReverse(gamepad1.x);
            intake.setUnjam(gamepad1.y); //|| sensor.getIsFull()
            /*if (sensor.getIsFilled()){
                gamepad1.rumble(250);
            }*/

            intake.updatePower();
            //intake.setFlintakePos(gamepad1.right_bumper, gamepad1.left_bumper);
            shooter.updatePower(Timer.getdTime());
            transfer.updatePower(gamepad1.right_trigger_pressed || gamepad1.left_trigger_pressed, gamepad1.x);




            double error=1500-shooter.getShooterVelocity2();
            telemetry.addData("servoPos", turret.turDir2servPos(turret.calcTargetHeading(turret.calcTargetX(), turret.calcTargetY())));
            telemetry.addData("theoretical tangle", turret.calcTargetHeading(turret.calcTargetX(), turret.calcTargetY()));
            telemetry.addData("stuff thats together", turret.getgud(turret.calcTargetX(), turret.calcTargetY()));
            telemetry.addData("ytarg", turret.calcTargetY());
            telemetry.addData("tangle", turret.getTurretAngle());
            telemetry.addData("xpos", odometry.getxPos());
            telemetry.addData("ypos", odometry.getyPos());
            telemetry.addData("heading", odometry.getHeading());
            telemetry.addData("radheading", odometry.getHeadingRad());
            telemetry.addData("turretpos", turret.turDir2servPos(turret.calcTargetHeading(turret.calcTargetX(), turret.calcTargetY())));
            telemetry.addData("tan", Math.atan2(Constants.TurretConstants.HIVEY-odometry.getyPos(), Constants.TurretConstants.HIVELX-odometry.getxPos()));
            telemetry.addData("power", shooter.getPower());
            telemetry.addData("power2", shooter.getPower2());
            telemetry.addData("shooter velocity1", shooter.getShooterVelocity());
            telemetry.addData("svel 2 ", shooter.getShooterVelocity2());
            //telemetry.addData("velocity", Shooter.velocity);
            telemetry.addData("shooterflag", shooter.getShooterFlag());
            telemetry.addData("error", error);
            telemetry.addData("p",error*Constants.ShooterConstants.KP);
            telemetry.addData("lastError", lastError);

            telemetry.addData("dTime", Timer.getdTime());
            telemetry.addData("d", (error-lastError)/Timer.getdTime()*Constants.ShooterConstants.KD);
            for (int i=1; i<=3; i++){
                telemetry.addData("sensor"+i, sensor.getState(i));
            }
            telemetry.update();

            lastError=error;

        }

    }


}
