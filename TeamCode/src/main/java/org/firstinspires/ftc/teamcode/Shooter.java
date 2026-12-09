package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Const;

import java.util.concurrent.CopyOnWriteArrayList;

import javax.net.ssl.StandardConstants;

public class Shooter {

    private static boolean shooterFlag=false;

    private DcMotorEx shooterMotor;
    private DcMotorEx shooterMotor2;
    private Servo servoBlocker;
    private Servo hood;
    private double lastError=0;
    private double lastError2=0;
    private double lastPosition=0;
    public static double i=0;
    public static double velocity=0;
    private Odometry odometry;
    private Turret turret;
    private double targetv=1470;
    private double d=0;
    private double vel=0;


    public Shooter(HardwareMap hardwareMap, Odometry odometry){
        this.odometry=odometry;
        shooterMotor=hardwareMap.get(DcMotorEx.class, "shooter");
        shooterMotor2=hardwareMap.get(DcMotorEx.class, "xtra^");
        shooterMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
        servoBlocker=hardwareMap.get(Servo.class, "blocker");
        hood=hardwareMap.get(Servo.class, "door");
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public boolean getShooterFlag(){
        return shooterFlag;
    }

    public void setShooterFlag(boolean newShooterFlag){
        shooterFlag=newShooterFlag;
    }

    public double getShooterVelocity(){
        return shooterMotor.getVelocity();
    }
    public double getShooterVelocity2(){
        return shooterMotor2.getVelocity();
    }

    public double calcShooterPID(double dTime){
        //targetv=calcShooterSpeed();
        targetv=1471;
        double position=shooterMotor2.getCurrentPosition();
        velocity=(position-lastPosition)/dTime*1000;
        double error=targetv-shooterMotor2.getVelocity();
        double p=error*Constants.ShooterConstants.KP;
        double d=(error-lastError)/dTime*Constants.ShooterConstants.KD;
        lastError=error;
        //i+=dTime*error;
        //return p+d+Constants.ShooterConstants.FF;
        return 1;
    }
    public double calcShooter2PID(double dTime){
        double position=shooterMotor2.getCurrentPosition();
        double error=-targetv-shooterMotor2.getVelocity();
        double p=error*Constants.ShooterConstants.KP;
        double d=(error-lastError2)/dTime*Constants.ShooterConstants.KD;
        lastError2=error;
        //i+=dTime*error;
        //return (p+d+Constants.ShooterConstants.FF);
        return 1;
    }
    public void updatePower(/*double distance, int velocity*/ double dTime){
        /*if ((2*Math.cos(Constants.ShooterConstants.SHOOTER_ANGLE)*(distance*Math.sin(Constants.ShooterConstants.SHOOTER_ANGLE)-1.2*Math.cos(Constants.ShooterConstants.SHOOTER_ANGLE)))<=0){
            shooterMotor.setPower(0);
            return;
        }*/
        if(shooterFlag){
            //shooterMotor.setPower(Range.clip(Constants.ShooterConstants.MAX_EXIT_SPEED*distance*Math.sqrt(9.81/(2*Math.cos(Constants.ShooterConstants.SHOOTER_ANGLE)*(distance*Math.sin(Constants.ShooterConstants.SHOOTER_ANGLE)-1.2*Math.cos(Constants.ShooterConstants.SHOOTER_ANGLE)))), 0, 1));
            //servoBlocker.setDirection(Servo.Direction.REVERSE);
            servoBlocker.setPosition(0.85);
            /*shooterMotor2.setPower(-1);
            shooterMotor.setPower(-1);
            return;*/
        }
        else {
            //servoBlocker.setDirection(Servo.Direction.FORWARD);
            servoBlocker.setPosition(1);
        }
        //shooterMotor.setPower(shooterMotor.getVelocity() < velocity ? 1:0);
        //vel=-calcShooterPID(dTime);

        targetv=1440;
        double db=0;
        double error=targetv-shooterMotor2.getVelocity();
        double velo=(error-lastError)/Timer.getdTime();
        double ev=shooterMotor.getVelocity()+velo*Constants.ShooterConstants.KD;

        if (error>db) {
            vel = -1;
        }else if (error<-db){vel=-0.3;}

        shooterMotor.setPower(vel);//vel*Constants.ShooterConstants.LEFT_MOTOR_RATIO);
        shooterMotor2.setPower(vel);//vel*Constants.ShooterConstants.RIGHT_MOTOR_RATIO);
    }

    public void updateShooterAngle(){
        d=Math.sqrt(Math.pow(odometry.getxPos(), 2)+Math.pow(odometry.getyPos(), 2));
        double shotAngle=Math.atan2(Constants.ShooterConstants.HIVE_HEIGHT, d);
        hood.setPosition(1-(90-shotAngle)/180);
    }

    public double calcShooterSpeed(){
        d=Math.sqrt(Math.pow(odometry.getxPos(), 2)+Math.pow(odometry.getyPos(), 2));
        double xspeed=d/Constants.ShooterConstants.HIVEX_TIME;
        return Math.sqrt(Math.pow(xspeed, 2)+Math.pow(Constants.ShooterConstants.HIVEY_SPEED, 2))* Constants.ShooterConstants.TpS2MpS;
    }

    public double getPower(){
        return shooterMotor.getPower();
    }
    public double getPower2(){
        return shooterMotor2.getPower();
    }

}
