package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
public class Odometry {
    private GoBildaPinpointDriver odometry;

    public void initializeOdometry(HardwareMap hardwareMap){
        odometry = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        odometry.setOffsets(-105, -45, DistanceUnit.MM);//-47.5, 107.5
        //odometry.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,GoBildaPinpointDriver.EncoderDirection.REVERSED);
        odometry.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odometry.resetPosAndIMU();
    }

    public void updateOdometry(){
        odometry.update(); //updates data
    }

    //methods for other classes to access odometry data
    public double getxPos(){
        double xpos = -odometry.getPosY(DistanceUnit.MM);
        return xpos;
    }
    public double getyPos(){
        double ypos = odometry.getPosX(DistanceUnit.MM);
        return ypos;
    }
    public double getHeading(){
        double heading = -odometry.getHeading(AngleUnit.DEGREES);
        return heading;
    }

    public double getHeadingRad(){
        double heading = -odometry.getHeading(AngleUnit.RADIANS);
        return heading;
    }

    public void zeroOdo(){//bottom left corner with robot facing forward
        odometry.resetPosAndIMU();
    }
}