package org.firstinspires.ftc.teamcode.nextgen.subsystem;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.lingura;

import org.firstinspires.ftc.teamcode.nextgen.util.Subsystem;

public class Lingura implements Subsystem {

    public enum State{
        DESCHIS,INCHIS,OFF
    }
    public State state = State.INCHIS;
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
            case DESCHIS:
                lingura.setPosition(0.79);
                break;
            case INCHIS:
                lingura.setPosition(0.89);
                break;
            case OFF :
                break;
        }
    }
}
