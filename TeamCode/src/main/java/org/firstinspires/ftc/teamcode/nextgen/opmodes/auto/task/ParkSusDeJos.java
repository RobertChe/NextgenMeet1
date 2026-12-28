package org.firstinspires.ftc.teamcode.nextgen.opmodes.auto.task;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.pinpointDriver;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.nextgen.commandBase.Scheduler;
import org.firstinspires.ftc.teamcode.nextgen.commandBase.Task;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.DriveTrain;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Floare;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Intake;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Lingura;
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.nextgen.util.Vector;

import java.util.concurrent.TimeUnit;

public class ParkSusDeJos {
    public Task currentTask;
    private ElapsedTime globalTimer,taskTimer;
    public double time = 0;
    private boolean newTask = true;
    public static Intake take;
    public static Shooter shoot;
    public static Lingura ling;
    public static DriveTrain driveTrain;
    public static Floare fl;
    public static Vector startingPos=new Vector(0,0,0);
    public static Vector park=new Vector(-63,0,0);
    public void init() {
        globalTimer = new ElapsedTime();
        taskTimer = new ElapsedTime();
        taskTimer = new ElapsedTime();
        driveTrain = new DriveTrain();
        ling = new Lingura();
        shoot = new Shooter();
        take = new Intake();
        fl = new Floare();
        driveTrain.setState(DriveTrain.State.AUTO);
        pinpointDriver.setPosition(new Pose2D(DistanceUnit.INCH, startingPos.getX(), startingPos.getY(), AngleUnit.DEGREES, startingPos.getZ()));
        Scheduler.reset();
        Task emptyTask = Task.named("emptyTask")
                .waitUntil(() -> false);
        Task task1= Task.named("park")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(park);
                    ling.setState(Lingura.State.INCHIS);
                    fl.setState(Floare.State.SUS);
                })
                .waitUntil(()->driveTrain.hasReachedTarget(2.,2,5))
                .then(emptyTask,()->{});
        currentTask=task1;
    }
    public void run(){
        driveTrain.periodic();
        shoot.periodic();
        ling.periodic();
        take.periodic();
        fl.periodic();
        Scheduler.run();
        time = taskTimer.time(TimeUnit.MILLISECONDS);
        currentTask.run();
        if (currentTask.readyToAdvance()) {
            taskTimer.reset();
            currentTask.runLeaveActionOnce();
            currentTask = currentTask.getNextTask();
            currentTask.reset();
            newTask = true;
        }
    }
}
