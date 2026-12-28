package org.firstinspires.ftc.teamcode.nextgen.opmodes.auto.task;

import static org.firstinspires.ftc.teamcode.nextgen.robot.Robot.initHardware;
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
import org.firstinspires.ftc.teamcode.nextgen.subsystem.Tureta;
import org.firstinspires.ftc.teamcode.nextgen.util.Vector;

import java.util.concurrent.TimeUnit;

public class AutoBunTask {
    public Task currentTask;
    private ElapsedTime globalTimer,taskTimer;
    public double time = 0;
    private boolean newTask = true;
    public static Intake take;
    public static Shooter shoot;
    public static Lingura ling;
    public static DriveTrain driveTrain;
    public static Floare fl;
    public static Vector startingPos=new Vector(7,62.76,-91.97);
    public static Vector startingPos1=new Vector(12.22,62.76,-87.97);
    public static Vector intoarce=new Vector(12.22,59.5,-0.18);
    public static Vector intoarce1234=new Vector(12.22,62.76,-0.18);
    public static Vector garden=new Vector(70.5,68 ,-0.18);
    public static Vector shoot21=new Vector(5,-61,86.5);
    public static Vector floareprep=new Vector(22.69,-38.99,-91.85);
    public static Vector floare=new Vector(18,-58,-91.85);
    public static Vector intermediarfloare2=new Vector(37,-38,24.75);
    public static Vector intermediarinter=new Vector(40,-38,24.75);
    public static Vector intermediarfloare3=new Vector(9,-40,24.75);
    public static Vector prepfloare2=new Vector(48.33,21,-0.69);
    public static Vector floare2=new Vector(62.5,21,-1.28);
    public static Vector park=new Vector(62.98,-25,88.65);
    public void init(){
        globalTimer = new ElapsedTime();
        taskTimer = new ElapsedTime();
        taskTimer = new ElapsedTime();
        driveTrain=new DriveTrain();
        ling=new Lingura();
        shoot=new Shooter();
        take=new Intake();
        fl=new Floare();
        driveTrain.setState(DriveTrain.State.AUTO);
        pinpointDriver.setPosition(new Pose2D(DistanceUnit.INCH,startingPos.getX(),startingPos.getY(), AngleUnit.DEGREES,startingPos.getZ()));
        Scheduler.reset();
        Task emptyTask = Task.named("emptyTask")
                .waitUntil(() -> false);
        Task task30= Task.named("park")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(park);
                    ling.setState(Lingura.State.INCHIS);
                })
                .waitUntil(()->time>500)
                .then(emptyTask,()->{});
        Task task29= Task.named("park")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(intermediarfloare3);
                })
                .waitUntil(()->time>200)
                .then(task30,()->{});
        Task task28= Task.named("shootultim")
                .onStart(()->{
                    taskTimer.reset();
                    ling.setState(Lingura.State.DESCHIS);
                })
                .waitUntil(()->time>1000)
                .then(task29,()->{});
        Task task27= Task.named("pozshootultim")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(shoot21);
                    fl.setState(Floare.State.SUS);
                })
                .waitUntil(()->time>1200)
                .then(task28,()->{});
        Task task26= Task.named("inter3")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(intermediarfloare3);
                    fl.setState(Floare.State.SUS);
                })
                .waitUntil(()->time>500)
                .then(task27,()->{});
        Task task25= Task.named("intermediarfata")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(intermediarinter);
                    fl.setState(Floare.State.SUS);
                })
                .waitUntil(()->time>2000)
                .then(task26,()->{});
        Task task24= Task.named("intoarcefloare2")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(prepfloare2);
                    driveTrain.setPiddamon(1);
                })
                .waitUntil(()->time>500)
                .then(task25,()->{});
        Task task23= Task.named("floare2jos")
                .onStart(()->{
                    taskTimer.reset();
                    fl.setState(Floare.State.JOS);
                })
                .waitUntil(()->time>800)
                .then(task24,()->{});
        Task task22= Task.named("floare2sus")
                .onStart(()->{
                    taskTimer.reset();
                    fl.setState(Floare.State.SEMISUS);
                })
                .waitUntil(()->time>100)
                .then(task23,()->{});
        Task task21= Task.named("floare2")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(floare2);
                    take.setState(Intake.State.ASPIRA);
                    fl.setState(Floare.State.JOS);
                    driveTrain.setPiddamon(0.6);
                })
                .waitUntil(()->time>900)
                .then(task22,()->{});
        Task task20= Task.named("prepfloare2")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(prepfloare2);
                    ling.setState(Lingura.State.INCHIS);
                })
                .waitUntil(()->time>2500)
                .then(task21,()->{});
        Task task19= Task.named("intermediarfl2")
                .onStart(()->{
                    taskTimer.reset();
                    ling.setState(Lingura.State.INCHIS);
                    driveTrain.setTargetPosition(intermediarfloare2);
                    shoot.setState(Shooter.State.AUTO4);
                })
                .waitUntil(()->time>500)
                .then(task20,()->{});
        Task task18= Task.named("shoot")
                .onStart(()->{
                    taskTimer.reset();
                    ling.setState(Lingura.State.DESCHIS);
                })
                .waitUntil(()->time>1500)
                .then(task19,()->{});
        Task task17= Task.named("pozshoot")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(shoot21);
                    fl.setState(Floare.State.SUS);
                })
                .waitUntil(()->time>1600)
                .then(task18,()->{});
        Task task16= Task.named("intoarcefloare")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(floareprep);
                    driveTrain.setPiddamon(1);
                })
                .waitUntil(()->time>500)
                .then(task17,()->{});
        Task task15= Task.named("floarejos")
                .onStart(()->{
                    taskTimer.reset();
                    fl.setState(Floare.State.JOS);
                })
                .waitUntil(()->time>800)
                .then(task16,()->{});
        Task task14= Task.named("floaresus")
                .onStart(()->{
                    taskTimer.reset();
                    fl.setState(Floare.State.SEMISUS);
                })
                .waitUntil(()->time>100)
                .then(task15,()->{});
        Task task13= Task.named("floare")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(floare);
                    fl.setState(Floare.State.JOS);
                    take.setState(Intake.State.ASPIRA);
                    shoot.setState(Shooter.State.AUTO3);
                    driveTrain.setPiddamon(0.6);
                })
                .waitUntil(()->time>900)
                .then(task14,()->{});
        Task task12= Task.named("prefloare")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(floareprep);
                    ling.setState(Lingura.State.INCHIS);
                })
                .waitUntil(()->time>1500)
                .then(task13,()->{});
        Task task11= Task.named("trage2")
                .onStart(()->{
                    taskTimer.reset();
                    ling.setState(Lingura.State.DESCHIS);
                })
                .waitUntil(()->time>1200)
                .then(task12,()->{});
        Task task10= Task.named("poztrage2")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(shoot21);
                    shoot.setState(Shooter.State.AUTO2);
                })
                .waitUntil(()->time>1000)
                .then(task11,()->{});
        Task task9= Task.named("intermediar3")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(intermediarfloare3);
                    shoot.setState(Shooter.State.AUTO2);
                })
                .waitUntil(()->time>600)
                .then(task10,()->{});
        Task task8= Task.named("intermediar2")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(intermediarinter);
                })
                .waitUntil(()->time>2000)
                .then(task9,()->{});
        Task task7= Task.named("prepfl2")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(prepfloare2);
                })
                .waitUntil(()->time>1000)
                .then(task8,()->{});
        Task task6= Task.named("garden")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(garden);
                    ling.setState(Lingura.State.INCHIS);
                })
                .waitUntil(()->time>1500)
                .then(task7,()->{});
        Task task5= Task.named("lipitperete")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(intoarce1234);
                    ling.setState(Lingura.State.INCHIS);
                })
                .waitUntil(()->time>200)
                .then(task6,()->{});
        Task task4= Task.named("intoarce")
                .onStart(()->{
                    taskTimer.reset();
                    driveTrain.setTargetPosition(intoarce);
                    ling.setState(Lingura.State.INCHIS);
                })
                .waitUntil(()->time>200)
                .then(task5,()->{});
        Task task3= Task.named("trage1")
                .onStart(()->{
                    taskTimer.reset();
                    ling.setState(Lingura.State.DESCHIS);
                })
                .waitUntil(()->time>1000)
                .then(task4,()->{});
        Task task2 = Task.named("velocity+intake")
                .onStart(()->{
                    taskTimer.reset();
                    take.setState(Intake.State.ASPIRA);
                })
                .waitUntil(()-> time>1000)
                .then(task3,()->{});
        Task task1 =Task.named("start")
                .onStart(()-> {
                    taskTimer.reset();
                    driveTrain.setTargetPosition(startingPos1);
                    shoot.setState(Shooter.State.AUTO1);
                    fl.setState(Floare.State.SUS);
                })
                .waitUntil(()-> driveTrain.hasReachedTarget(3,3,10))
                .then(task2, ()-> {});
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
