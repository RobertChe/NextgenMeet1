package org.firstinspires.ftc.teamcode.nextgen.subsystem;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.pinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.nextgen.util.Subsystem;

public class TeleDash implements Subsystem {
    public static double prevI,prevJ;
    public static double prevX,prevY,crescendoX,crescendoY;
    public static char [][] teren={
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
            {'.','.','.','.','.','.','.','.','.','.','.','.','.'},
    };
    @Override
    public void periodic() {
        crescendoX=pinpointDriver.getPosX(DistanceUnit.INCH)-prevX;
        crescendoY=pinpointDriver.getPosY(DistanceUnit.INCH)-prevY;
        if(crescendoX>12){
            prevX=pinpointDriver.getPosX(DistanceUnit.INCH);
            crescendoX=0;
            prevJ++;
        }
        if(crescendoX<12){
            prevX=pinpointDriver.getPosX(DistanceUnit.INCH);
            crescendoX=0;
            prevJ--;
        }
        if(crescendoX>12){
            prevX=pinpointDriver.getPosX(DistanceUnit.INCH);
            crescendoX=0;
            prevJ++;
        }
        if(crescendoY>12){
            prevY=pinpointDriver.getPosY(DistanceUnit.INCH);
            crescendoY=0;
            prevI++;
        }
        if(crescendoY<12){
            prevY=pinpointDriver.getPosY(DistanceUnit.INCH);
            crescendoY=0;
            prevI--;
        }
    }
}
