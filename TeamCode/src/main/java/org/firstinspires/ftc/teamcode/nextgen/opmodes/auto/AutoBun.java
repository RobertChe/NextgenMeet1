package org.firstinspires.ftc.teamcode.nextgen.opmodes.auto;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.initHardware;
import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.tur1;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yCurrent;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.zCurrent;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.nextgen.commandBase.Scheduler;
import org.firstinspires.ftc.teamcode.nextgen.opmodes.auto.task.AutoBunTask;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Lingura;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Tureta;
import org.firstinspires.ftc.teamcode.nextgen.util.Drawing;

@Autonomous(name="AutoBun")
public class AutoBun extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        initHardware(hardwareMap);
        Drawing drawing = new Drawing();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        TelemetryPacket packet;
        double loopTime=0,loop;
        AutoBunTask autoBunTask=new AutoBunTask();
        Lingura ling = new Lingura();
        DriveTrain driveTrain= new DriveTrain();
        autoBunTask.init();
        waitForStart();
        ling.setState(Lingura.State.INCHIS);
        driveTrain.setState(DriveTrain.State.AUTO);
        tur1.setPosition(0.52);
        while(opModeIsActive()){
            loop = System.nanoTime();
            Scheduler.run();
            packet = new TelemetryPacket();
            drawing.drawImage(packet.fieldOverlay(),new Pose2d(xCurrent,yCurrent,zCurrent));
            telemetry.addData("hz",1e9/(loop-loopTime));
            telemetry.update();
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            autoBunTask.run();
            loopTime = loop;
        }
    }
}
