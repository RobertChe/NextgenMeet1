package org.firstinspires.ftc.teamcode.nextgen.subsystem;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.leftFront;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.leftRear;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.pinpointDriver;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.rightFront;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.rightRear;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xD;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xI;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xOffset;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xP;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xTarget;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yD;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yI;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yOffset;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yP;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yTarget;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zD;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zI;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zP;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zTarget;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.nextgen.util.Subsystem;
import org.firstinspires.ftc.teamcode.nextgen.util.Variabile;
import org.firstinspires.ftc.teamcode.nextgen.util.Vector;
public class DriveTrain implements Subsystem {
    public PIDController xPID= new PIDController(xP, xI, xD), yPID = new PIDController(yP, yI, yD), zPID = new PIDController(zP, zI, zD);
    public enum State{
         DRIVE,AUTO,OFF
    }
    public DriveTrain(){
        pinpointDriver.setOffsets(DistanceUnit.INCH.fromInches(xOffset),DistanceUnit.INCH.fromInches(yOffset),DistanceUnit.INCH);
    }
    public State state = State.OFF;

    public void setState(State state) {
        if(this.state!= state){
            this.state = state;
        }
    }
    public State getState() {
        return state;
    }

    public double[] powerArray = new double[4];
    public void setPowerVector(Vector powerVector){
        double d = Math.max(Math.abs(powerVector.getY())+Math.abs(powerVector.getX())+Math.abs(powerVector.getZ()),1);
        powerArray[0]=(powerVector.getY()+ powerVector.getX()+ powerVector.getZ())/d;
        powerArray[1]=(powerVector.getY()- powerVector.getX()+ powerVector.getZ())/d;
        powerArray[2]=(powerVector.getY()-powerVector.getX()-powerVector.getZ())/d;
        powerArray[3]=(powerVector.getY()+powerVector.getX()-powerVector.getZ())/d;
    }
 public void setTargetPosition(Vector vector){
        xTarget= vector.getX();
        yTarget = vector.getY();
        zTarget= vector.getZ();
 }
   public boolean hasReachedTarget(double xM, double yM, double zM){
       return Math.abs(xTarget-xCurrent)<xM && Math.abs(yTarget - yCurrent)<yM && Math.abs(zTarget - Math.toDegrees(zCurrent))<zM;
   }
   public static double piddamon=1;
   public static void setPiddamon(double piddamonnou){
       piddamon=piddamonnou;
   }

    @Override
    public void periodic() {
        switch (state){
            case DRIVE:
                pinpointDriver.update();
                leftFront.setPower(powerArray[0]);
                leftRear.setPower(powerArray[1]);
                rightFront.setPower(powerArray[2]);
                rightRear.setPower(powerArray[3]);
                xCurrent=pinpointDriver.getPosX(DistanceUnit.INCH);
                yCurrent=pinpointDriver.getPosY(DistanceUnit.INCH);
                zCurrent=pinpointDriver.getHeading(AngleUnit.RADIANS);
                break;
            case AUTO:
                pinpointDriver.update();
                /*
                xPID.setPID(xP,xI,xD);
                yPID.setPID(yP,yI,yD);
                zPID.setPID(zP,zI,zD);
                 */
                xCurrent=pinpointDriver.getPosX(DistanceUnit.INCH);
                yCurrent=pinpointDriver.getPosY(DistanceUnit.INCH);
                zCurrent=pinpointDriver.getHeading(AngleUnit.RADIANS);
                double x = xPID.calculate(xCurrent,xTarget);
                double y = yPID.calculate(yTarget,yCurrent);
                double angle = pinpointDriver.getHeading(AngleUnit.RADIANS);
                double error = Math.toRadians(zTarget) - angle;
                if(Math.abs(error)>Math.PI)
                    error=-Math.signum(error)*(2*Math.PI-Math.abs(error));
                double z = zPID.calculate(error,0);
                double x_rotation = x*Math.cos(angle) - y*Math.sin(angle);
                double y_rotation = x*Math.sin(angle) + y*Math.cos(angle);
                double denominator = Math.max(Math.abs(x_rotation) + Math.abs(y_rotation) + Math.abs(z), 1.0);
                leftFront.setPower(((x_rotation + y_rotation + z) / denominator)*piddamon);
                rightFront.setPower(((x_rotation - y_rotation - z) / denominator)*piddamon);
                leftRear.setPower(((x_rotation - y_rotation + z) / denominator)*piddamon);
                rightRear.setPower(((x_rotation+ y_rotation- z) / denominator)*piddamon);
                break;
            case OFF:
                break;
        }
    }
}
