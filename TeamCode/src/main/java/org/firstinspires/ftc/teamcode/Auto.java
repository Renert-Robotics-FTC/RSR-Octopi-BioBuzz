package org.firstinspires.ftc.teamcode;
//imports
import static java.lang.Boolean.FALSE;
import static java.lang.Boolean.TRUE;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "IDK how to do this")
public class Auto extends LinearOpMode{


    @Override
    public void runOpMode(){
        Odometry odometry = new Odometry();
        odometry.initializeOdometry(hardwareMap);

        DriveSubsystem driveSubsystem = new DriveSubsystem(hardwareMap, odometry);

        Turret turret = new Turret(hardwareMap, odometry);
        Shooter shooter=new Shooter(hardwareMap, odometry);
        //Intake intake =new Intake(hardwareMap);
        Transfer transfer=new Transfer(hardwareMap);

        double time = 0;
        double lastTime=0;
        double dTime=0;
        double lastError=0;

        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        telemetry.addLine("Ready!");
        telemetry.update();

        waitForStart();

        timer.reset();

        while (opModeIsActive()) {
            time=timer.milliseconds();
            dTime= time-lastTime;
            lastTime=time;

            double error=1421-shooter.getShooterVelocity();
            shooter.updatePower(dTime);
            //intake.updatePower();
            shooter.setShooterFlag(true);
            if (time > 9000) {
                transfer.updatePower(true, false);
                shooter.setShooterFlag(true);
            }
            if (time > 11000) {
                driveSubsystem.drive(1, 0.7, 0);
            }
            if (time > 14000) {
                driveSubsystem.drive(0, 1, 0);
            }
            if (time > 14300){
                driveSubsystem.drive(-1, 0, 0);
            if (time > 14440){
                driveSubsystem.stop();
                shooter.setShooterFlag(false);
            }
            }

            telemetry.addData("time", time);
            telemetry.addData("ypos", odometry.getyPos());
            telemetry.addData("heading", odometry.getHeading());
            telemetry.addData("power", shooter.getPower());
            telemetry.addData("velocity", shooter.getShooterVelocity());
            telemetry.addData("shooterflag", shooter.getShooterFlag());
            telemetry.addData("error", error);
            telemetry.addData("p",error*Constants.ShooterConstants.KP);
            telemetry.addData("lastError", lastError);
            telemetry.addData("dTime", dTime);
            telemetry.addData("d", (error-lastError)/dTime*Constants.ShooterConstants.KD);
            telemetry.update();

            lastError=error;

        }

    }


}
