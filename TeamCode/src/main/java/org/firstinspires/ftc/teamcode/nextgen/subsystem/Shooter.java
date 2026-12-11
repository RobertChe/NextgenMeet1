package org.firstinspires.ftc.teamcode.nextgen.subsystem;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.primshooter;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.secshooter;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.kD;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.kI;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.kP;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.linV;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.power;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velo;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velocityAuto1;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velocityAuto2;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velocityAuto3;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velocityAuto4;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velocityTeleOp;

import com.arcrobotics.ftclib.controller.PIDController;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.nextgen.util.Subsystem;

public class Shooter implements Subsystem {
    public enum State{
        OFF,SHOOT,AUTO1, AUTO2, AUTO3, AUTO4, AUTO5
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
    public PIDController pidController=new PIDController(kP,kI,kD);
    @Override
    public void periodic() {
        switch(state){
            case SHOOT:
                velo = -primshooter.getVelocity(AngleUnit.RADIANS);
                linV = velo * 1.9;
                power = pidController.calculate(linV,velocityTeleOp);
                primshooter.setPower(power);
                secshooter.setPower(power);
                break;
            case AUTO1:
                velo =- primshooter.getVelocity(AngleUnit.RADIANS);
                linV = velo * 1.9;
                power = pidController.calculate(linV,velocityAuto1);
                primshooter.setPower(power);
                secshooter.setPower(power);
                break;
            case AUTO2:
                velo = -primshooter.getVelocity(AngleUnit.RADIANS);
                linV = velo * 1.9;
                power = pidController.calculate(linV,velocityAuto2);
                primshooter.setPower(power);
                secshooter.setPower(power);
                break;
            case AUTO3:
                velo = -primshooter.getVelocity(AngleUnit.RADIANS);
                linV = velo * 1.9;
                power = pidController.calculate(linV,velocityAuto3);
                primshooter.setPower(power);
                secshooter.setPower(power);
                break;
            case AUTO4:
                velo =- primshooter.getVelocity(AngleUnit.RADIANS);
                linV = velo * 1.9;
                power = pidController.calculate(linV,velocityAuto4);
                primshooter.setPower(power);
                secshooter.setPower(power);
                break;
            case OFF:
                primshooter.setPower(0);
                secshooter.setPower(0);
                break;
        }
    }
}


