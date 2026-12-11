package org.firstinspires.ftc.teamcode.nextgen.subsystem;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.intake1;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.intake2;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.primshooter;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.secshooter;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.power;

import org.firstinspires.ftc.teamcode.nextgen.util.Subsystem;

public class Intake implements Subsystem {
    public enum State{
        ASPIRA,SCUIPA,OFF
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
    @Override
    public void periodic() {
        switch(state){
            case ASPIRA:
                intake1.setPower(1);
                intake2.setPower(1);
                break;
            case SCUIPA:
                intake1.setPower(-0.6);
                intake2.setPower(-0.6);
                break;
            case OFF:
                intake1.setPower(0);
                intake2.setPower(0);
                break;
        }
    }
}
