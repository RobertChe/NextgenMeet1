package org.firstinspires.ftc.teamcode.nextgen.opmodes.teleop;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.initHardware;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.pinpointDriver;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zCurrent;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.arcrobotics.ftclib.gamepad.TriggerReader;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.nextgen.util.Drawing;
import org.firstinspires.ftc.teamcode.nextgen.util.Vector;

@TeleOp(name="PIDTest")
public class PIDTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        initHardware(hardwareMap);
        double loop,loopTime=0;
        GamepadEx g1 = new GamepadEx(gamepad1);
        TriggerReader rtReader = new TriggerReader(g1, GamepadKeys.Trigger.RIGHT_TRIGGER);
        TriggerReader ltReader = new TriggerReader(g1, GamepadKeys.Trigger.LEFT_TRIGGER);
        Drawing drawing = new Drawing();
        DriveTrain driveTrain = new DriveTrain();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        TelemetryPacket packet;
        driveTrain.setState(DriveTrain.State.AUTO);
        Shooter shoot=new Shooter();
        shoot.setState(Shooter.State.SHOOT);
        pinpointDriver.resetPosAndIMU();
        waitForStart();
        while (opModeIsActive()) {
            loop = System.nanoTime();
            telemetry.addData("x",pinpointDriver.getPosX(DistanceUnit.INCH));
            telemetry.addData("y",-pinpointDriver.getPosY(DistanceUnit.INCH));
            telemetry.addData("z",pinpointDriver.getHeading(AngleUnit.DEGREES));
            g1.readButtons();
            rtReader.readValue();
            ltReader.readValue();
            packet = new TelemetryPacket();
            drawing.drawImage(packet.fieldOverlay(),new Pose2d(xCurrent,yCurrent,zCurrent));
            //NU MODIFICI DRAWING
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            driveTrain.periodic();
            shoot.periodic();
            telemetry.addData("hz",1e9/(loop-loopTime));
            loopTime = loop;
            telemetry.update();
        }
    }
}
