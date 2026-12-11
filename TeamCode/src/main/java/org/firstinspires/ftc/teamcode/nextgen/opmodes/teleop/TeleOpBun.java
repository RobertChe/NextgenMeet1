package org.firstinspires.ftc.teamcode.nextgen.opmodes.teleop;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.controlHub;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.expansionHub;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.floare;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.initHardware;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.lingura;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.pinpointDriver;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.tur1;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.tur2;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.blue;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.green;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.linV;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.red;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.servopoz;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.velocityTeleOp;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zCurrent;

import android.graphics.Color;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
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
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Tureta;
import org.firstinspires.ftc.teamcode.nextgen.util.Drawing;
import org.firstinspires.ftc.teamcode.nextgen.util.Vector;

import java.util.concurrent.TimeUnit;
@Config
@TeleOp(name="TeleOpBun")
public class TeleOpBun extends LinearOpMode {
    private boolean activShooter=false;
    private boolean arunc=false;
    public static int pl1=0;
    public static int pl2=0;
    public static int pl3=0;
    @Override
    public void runOpMode() throws InterruptedException {
        initHardware(hardwareMap);
        double loopTime=0,loop;
        GamepadEx g1 = new GamepadEx(gamepad1);
        TriggerReader rtReader = new TriggerReader(g1, GamepadKeys.Trigger.RIGHT_TRIGGER);
        TriggerReader ltReader = new TriggerReader(g1, GamepadKeys.Trigger.LEFT_TRIGGER);
        Drawing drawing = new Drawing();
        DriveTrain driveTrain = new DriveTrain();
        Lingura ling = new Lingura();
        Shooter shoot=new Shooter();
        Intake take= new Intake();
        Floare fl =new Floare();
       // Tureta tureta=new Tureta(Tureta.Alliance.BLUE);
        ElapsedTime timer = new ElapsedTime();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        TelemetryPacket packet;
        fl.setState(Floare.State.SUS);
        ling.setState(Lingura.State.INCHIS);
        driveTrain.setState(DriveTrain.State.DRIVE);
        pinpointDriver.resetPosAndIMU();
        waitForStart();
        while (opModeIsActive()) {
            //tur1.setPosition(servopoz);
           // tur2.setPosition(servopoz);
            if(g1.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)){
                if(yCurrent>0){
                    driveTrain.setState(DriveTrain.State.AUTO);
                    driveTrain.setTargetPosition(new Vector(8.3,61.2,-91.1));
                }else{
                    driveTrain.setState(DriveTrain.State.AUTO);
                    driveTrain.setTargetPosition(new Vector(8.3,-61.2,87.7));
                }
            }
            if(driveTrain.hasReachedTarget(3,3,10)){
                driveTrain.setState(DriveTrain.State.DRIVE);
            }
            if(g1.wasJustReleased(GamepadKeys.Button.LEFT_BUMPER)){
                driveTrain.setState(DriveTrain.State.DRIVE);
            }
            if(g1.wasJustPressed((GamepadKeys.Button.Y))){
                //pinpointDriver.setPosition(new Pose2D(DistanceUnit.INCH,-0.02,-0.68,AngleUnit.DEGREES,0));
                pinpointDriver.setPosition(new Pose2D(DistanceUnit.INCH,-0.02,-0.68,AngleUnit.DEGREES,0));
            }

            controlHub.setConstant(Color.rgb(red,green,blue));
            expansionHub.setConstant(Color.rgb(red,green,blue));
            loop = System.nanoTime();
            telemetry.addData("x",pinpointDriver.getPosX(DistanceUnit.INCH));
            telemetry.addData("y",-pinpointDriver.getPosY(DistanceUnit.INCH));
            telemetry.addData("z",pinpointDriver.getHeading(AngleUnit.DEGREES));
            telemetry.addData("poztureta",Tureta.poztureta);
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
            telemetry.addData("velocity",linV);
            telemetry.addData("targetVelocity",velocityTeleOp);
            telemetry.update();
            driveTrain.periodic();
            ling.periodic();
            shoot.periodic();
            take.periodic();
            fl.periodic();
           // tureta.periodic();
        }
    }
}
