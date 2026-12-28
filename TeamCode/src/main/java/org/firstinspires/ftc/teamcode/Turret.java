package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.PwmControl;

public class Turret {

    private Servo turret1;
    private Servo turret2;
    private Odometry odometry;
    private static double hivex= Constants.TurretConstants.HIVELX;

    public Turret(HardwareMap hardwareMap, Odometry odometry) {
        this.odometry=odometry;
        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");

        PwmControl.PwmRange fullRange = new PwmControl.PwmRange(500, 2500);
        if (turret1 instanceof PwmControl) {
            ((PwmControl) turret1).setPwmRange(fullRange);
        }
        if (turret2 instanceof PwmControl) {
            ((PwmControl) turret2).setPwmRange(fullRange);
        }
    }

    public double calcTargetX(){
        /*if (odometry.getxPos()>Constants.TurretConstants.HIVELXPOS){
            return Constants.TurretConstants.HIVELX;
        }
        else if (odometry.getxPos()<Constants.TurretConstants.HIVERXPOS){
            return Constants.TurretConstants.HIVERX;
        }
        return (Constants.TurretConstants.HIVELX+Constants.TurretConstants.HIVERX)/2;*/
        if (odometry.getxPos()>Constants.TurretConstants.HIVEXFLIP){
            return Constants.TurretConstants.HIVERX;
        }else{
            return Constants.TurretConstants.HIVELX;
        }
    }
    public double calcTargetY(){
        return Constants.TurretConstants.HIVEY;
    }
    public double calcxneg(){
        if (odometry.getxPos()>Constants.TurretConstants.HIVEXFLIP){
            return -1;
        }else{
            return 1;
        }
    }
    public double calcTargetHeading(double hivex, double hivey){
        double dx=hivex-odometry.getxPos();
        double dy=hivey-odometry.getyPos();
        double tpos= -Math.toDegrees(Math.atan2(dy, dx)+odometry.getHeadingRad())/*+Constants.TurretConstants.DEGOFFSET*/ +Constants.TurretConstants.TARGHEADOFFSET;
        return tpos;
    }

    public double turDir2servPos(double turDir){
        return (turDir+Constants.TurretConstants.HALFROTLIM)/Constants.TurretConstants.FULLROTLIM % 1;
    }

    public void updateTurret(){
        double vel=turDir2servPos(calcTargetHeading(calcTargetX(), calcTargetY()));
        turret1.setPosition(vel);
        turret2.setPosition(vel);
        /*switch (axyb){
            case 'a':
                turret1.setPosition();
        }*/
        //turret1.setPosition(0);
        //turret2.setPosition(0);
    }

    public double getTurretAngle(){
        return turret2.getPosition();
    }
    public String getgud(double hivex, double hivey){
        double dx=hivex-odometry.getxPos();
        double dy=hivey-odometry.getyPos();
        int angle=(int)Math.toDegrees(Math.atan2(dy, dx));
        int headingo=(int)Math.toDegrees(odometry.getHeadingRad());/*+Constants.TurretConstants.DEGOFFSET*/
        double ninety=Constants.TurretConstants.TARGHEADOFFSET;
        return angle+",  "+headingo+",  "+ninety;
    }

    public double getwhy(){
        return calcTargetY();
    }



}
