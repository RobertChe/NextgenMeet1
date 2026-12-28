package org.firstinspires.ftc.teamcode.nextgen.opmodes.teleop;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.controlHub;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.expansionHub;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.initHardware;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.pinpointDriver;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.primshooter;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.secshooter;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.tur1;
import static org.firstinspires.ftc.teamcode.nextgen.subsystem.Shooter.finalip;
import static org.firstinspires.ftc.teamcode.nextgen.subsystem.Shooter.pidController;
import static org.firstinspires.ftc.teamcode.nextgen.subsystem.Tureta.poztureta;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.blue;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.green;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.increment;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.linV;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.power;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.red;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velo;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velocityTeleOp;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xOffset;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yOffset;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zCurrent;

import android.graphics.Color;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.arcrobotics.ftclib.gamepad.TriggerReader;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Floare;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Intake;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Lingura;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.TeleDash;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Tureta;
import org.firstinspires.ftc.teamcode.nextgen.util.Drawing;
import org.firstinspires.ftc.teamcode.nextgen.util.Vector;

import java.util.concurrent.TimeUnit;
@TeleOp(name="TeleOpBlue")
public class TeleOpBlue extends LinearOpMode {
    private boolean activShooter=false;
    private boolean arunc=false;
    private boolean activrumble=true;
    private boolean activtureta=false;
    private ElapsedTime vibrare;
    @Override
    public void runOpMode() throws InterruptedException {
        initHardware(hardwareMap);
        GamepadEx g1 = new GamepadEx(gamepad1);
        TriggerReader rtReader = new TriggerReader(g1, GamepadKeys.Trigger.RIGHT_TRIGGER);
        TriggerReader ltReader = new TriggerReader(g1, GamepadKeys.Trigger.LEFT_TRIGGER);
        Drawing drawing = new Drawing();
        DriveTrain driveTrain = new DriveTrain();
        Lingura ling = new Lingura();
        Shooter shoot=new Shooter();
        Intake take= new Intake();
        Floare fl =new Floare();
        Tureta tureta=new Tureta(Tureta.Alliance.BLUE);
        TeleDash teleDash=new TeleDash();
        ElapsedTime timer = new ElapsedTime();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        TelemetryPacket packet;
        fl.setState(Floare.State.SUS);
        ling.setState(Lingura.State.INCHIS);
        driveTrain.setState(DriveTrain.State.DRIVE);
        tureta.setState(Tureta.State.TELEOP);
        pinpointDriver.resetPosAndIMU();
        waitForStart();
        tur1.setPosition(0.52);
        vibrare=new ElapsedTime();
        while (opModeIsActive()) {
            if(g1.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)){
                if(yCurrent>0){
                    driveTrain.setState(DriveTrain.State.AUTO);
                    driveTrain.setTargetPosition(new Vector(11.49,60.86,-90));
                }else{
                    driveTrain.setState(DriveTrain.State.AUTO);
                    driveTrain.setTargetPosition(new Vector(7.4,-62.6,90));
                }
            }
            if(driveTrain.hasReachedTarget(3,3,10)){
                driveTrain.setState(DriveTrain.State.DRIVE);
            }
            if(g1.wasJustReleased(GamepadKeys.Button.LEFT_BUMPER)){
                driveTrain.setState(DriveTrain.State.DRIVE);
            }
            if(poztureta-increment>0&&activtureta){
                if(gamepad1.dpad_left){
                    increment-=0.01;
                }
            }
            if(poztureta+increment<1&&activtureta){
                if(gamepad1.dpad_right){
                    increment+=0.01;
                }
            }
            if(g1.wasJustPressed((GamepadKeys.Button.DPAD_DOWN))){
                pinpointDriver.setPosition(new Pose2D(DistanceUnit.INCH,60.36,-62.35, AngleUnit.DEGREES,-88.97));
                teleDash.prevI=12;
                teleDash.prevJ=12;
                teleDash.prevX=pinpointDriver.getPosX(DistanceUnit.INCH);
                teleDash.prevY=pinpointDriver.getPosY(DistanceUnit.INCH);
                teleDash.crescendoX=0;
                teleDash.crescendoY=0;
                activtureta=true;
            }
            if(g1.wasJustPressed((GamepadKeys.Button.DPAD_UP))){
                increment=0;
            }
            controlHub.setConstant(Color.rgb(red,green,blue));
            expansionHub.setConstant(Color.rgb(red,green,blue));
            g1.readButtons();
            rtReader.readValue();
            ltReader.readValue();
            packet = new TelemetryPacket();
            driveTrain.setPowerVector(new Vector(gamepad1.left_stick_x,-gamepad1.left_stick_y, gamepad1.right_stick_x));
            if(activShooter){
              shoot.setState(Shooter.State.SHOOT);
            }
            if(g1.wasJustPressed(GamepadKeys.Button.X)){
                activShooter=true;
            }
            if(g1.wasJustPressed(GamepadKeys.Button.B)){
                shoot.setState(Shooter.State.OFF);
                activShooter=false;
            }
            if(rtReader.wasJustPressed()){
              take.setState(Intake.State.ASPIRA);
            }
            if(rtReader.wasJustReleased()){
              take.setState(Intake.State.OFF);
            }
            if(ltReader.wasJustPressed()){
                take.setState(Intake.State.SCUIPA);
            }
            if(ltReader.wasJustReleased()){
                take.setState(Intake.State.OFF);
            }
            if(g1.wasJustPressed(GamepadKeys.Button.A) && !arunc){
                arunc=true;
                timer.reset();
                take.setState(Intake.State.ASPIRA);
                ling.setState(Lingura.State.DESCHIS);
            }
            if(arunc && timer.time(TimeUnit.MILLISECONDS)>1250){
                ling.setState(Lingura.State.INCHIS);
                arunc = false;
                take.setState(Intake.State.OFF);
            }
            if(g1.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)){
                fl.setState(Floare.State.JOS);
            }
            if(g1.wasJustReleased(GamepadKeys.Button.RIGHT_BUMPER)){
                fl.setState(Floare.State.SUS);
            }
            drawing.drawImage(packet.fieldOverlay(),new Pose2d(xCurrent,yCurrent,zCurrent));
            //NU MODIFICI DRAWING
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            driveTrain.periodic();
            ling.periodic();
            take.periodic();
            fl.periodic();
            if(activtureta){
                tureta.periodic();
                shoot.periodic();
            }
            if(!activShooter){
              /*  velocityTeleOp=6.52;
                velo = -primshooter.getVelocity(AngleUnit.RADIANS);
                linV = velo * 1.9;
                power = pidController.calculate(linV,velocityTeleOp);
                primshooter.setPower(power);
                secshooter.setPower(power);
               */
            }
            if(vibrare.time(TimeUnit.SECONDS)>10&&activrumble){
                gamepad1.rumble(1000);
            }
            if(vibrare.time(TimeUnit.SECONDS)>11){
                activrumble=false;
            }
            telemetry.addData("x",pinpointDriver.getPosX(DistanceUnit.INCH));
            telemetry.addData("y",-pinpointDriver.getPosY(DistanceUnit.INCH));
            telemetry.addData("z",pinpointDriver.getHeading(AngleUnit.DEGREES));
            telemetry.addData("ipfinal",finalip);
            telemetry.addData("poztureta",Tureta.poztureta);
            telemetry.addData("increment",increment);
            telemetry.addData("velocity",linV);
            telemetry.addData("targetVelocity",velocityTeleOp);
            telemetry.update();
            pinpointDriver.setOffsets(DistanceUnit.INCH.fromInches(xOffset),DistanceUnit.INCH.fromInches(yOffset),DistanceUnit.INCH);
        }
    }
}
