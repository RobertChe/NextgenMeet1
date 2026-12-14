package org.firstinspires.ftc.teamcode.nextgen.subsystem;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.floare;

import org.firstinspires.ftc.teamcode.nextgen.util.Subsystem;

public class Floare implements Subsystem {
    public enum State{
        SUS, JOS,JOS2,SEMISUS
    }
    State state = State.SUS;
    public void setState(State state) {
        if(this.state!=state){
            this.state=state;
        }
    }
    public State getState(){
        return state;
    }
    @Override
    public void periodic() {
        switch (state){
            case SUS:
                floare.setPosition(0.55);
                break;
            case JOS:
                floare.setPosition(0.90);
                break;
            case JOS2:
                floare.setPosition(0.90);
                break;
            case SEMISUS:
                floare.setPosition(0.67);
                break;
        }
    }
}
