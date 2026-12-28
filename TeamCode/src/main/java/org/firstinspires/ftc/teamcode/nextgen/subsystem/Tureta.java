package org.firstinspires.ftc.teamcode.nextgen.subsystem;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.tur1;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.tur2;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.increment;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.turetatargetpoz;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velocityTeleOp;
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
    public static double goalX ,goalY,poztureta;
    public  static  double Targetyred, TargetXred;

    public static double Targetyblue, TargetXblue;
    public static double dx,dy,zgoal,robotHeading,baseAngle;
    public enum State{
        AUTO,TELEOP
    }
    public State state = State.AUTO;
    public void setState(State state) {
        if(this.state!= state){
            this.state = state;
        }
    }
    public State getState() {
        return state;
    }
    public void setPosTureta(double poztur){
        poztureta=poztur;
    }
    public enum Alliance{
        RED,BLUE
    }
    public static boolean INIT = false;
    private Alliance alliance = Alliance.RED;

    @Override
    public void periodic() {
        switch (state){
            case TELEOP:
                if(yCurrent<0){
                TargetXblue = 7;
                Targetyblue = -11.8;
                TargetXred = 7;
                Targetyred = -11.8;
                }else{
                TargetXblue = 10;
                Targetyblue = 13.8;
                TargetXred = 10;
                Targetyred = 13.8;
                }
                dx = goalX - xCurrent;
                dy = goalY - yCurrent;
                zgoal = Math.toDegrees(Math.atan2(dy, dx));
                robotHeading = Math.toDegrees(zCurrent);
                baseAngle = AngleUnit.normalizeDegrees(robotHeading-zgoal);
                //daca in stanga skunt pozitive
                finalTargetAngle = Range.clip(baseAngle, -80, 80);
                poztureta = LUT.get(finalTargetAngle);
                tur1.setPosition(poztureta+increment);
                break;
            case AUTO:
                tur1.setPosition(turetatargetpoz);
                break;
        }
    }
    public Tureta(Alliance alliance){
        this.alliance = alliance;
        if (this.alliance == Alliance.RED) {
            goalX = TargetXred; goalY = Targetyred;
        } else {
            goalX = TargetXblue; goalY = Targetyblue;
        }
        LUT.add(-90,0.04);
        LUT.add(0,0.52);
        LUT.add(90,1);
        LUT.createLUT();
    }
}
