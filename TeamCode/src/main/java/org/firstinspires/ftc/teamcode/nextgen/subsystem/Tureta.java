package org.firstinspires.ftc.teamcode.nextgen.subsystem;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.tur1;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.tur2;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zCurrent;

import com.arcrobotics.ftclib.util.InterpLUT;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.nextgen.util.Subsystem;

public class Tureta implements Subsystem {
    public InterpLUT LUT = new InterpLUT();
    public static double finalTargetAngle = 0;
    public static double TargetXRed,TargetYRed;
    public static double TargetXBlue,TargetYBlue;
    public static double goalX ,goalY,poztureta;
    public enum Alliance{
        RED,BLUE
    }
    private Alliance alliance=Alliance.BLUE;
    @Override
    public void periodic() {
        if(yCurrent<0){
            TargetXBlue = 10;
            TargetYBlue = -11.8;
            TargetXRed= -15;
            TargetYRed = -9;
        }else{
            TargetXBlue = 11;
            TargetYBlue = 13.8;
            TargetXRed= -15.9;
            TargetYRed =17.4;
        }
        if (this.alliance == Alliance.RED) {
            goalX = TargetXRed; goalY = TargetYRed;
        } else {
            goalX = TargetXBlue; goalY = TargetYBlue;
        }
        double dx = goalX - xCurrent;
        double dy = goalY - yCurrent;
        double zgoal = Math.toDegrees(Math.atan2(dy, dx));
        double robotHeading = Math.toDegrees(zCurrent);
        double baseAngle = AngleUnit.normalizeDegrees(robotHeading-zgoal);
        //daca in stanga sunt pozitive
        finalTargetAngle = Range.clip(baseAngle, -80, 80);
        poztureta = LUT.get(finalTargetAngle);
        tur1.setPosition(poztureta);
        //tur2.setPosition(poztureta);
    }
    public Tureta(Alliance alliance){
        this.alliance = alliance;
        LUT.add(-90,0.04);
        LUT.add(0,0.52);
        LUT.add(90,1);
        LUT.createLUT();
    }
}
