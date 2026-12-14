package org.firstinspires.ftc.teamcode.nextgen.robot;

import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.blue;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.green;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.red;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.xOffset;
import static org.firstinspires.ftc.teamcode.nextgen.util.Variabile.yOffset;

import android.graphics.Color;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Robot {
    public static DcMotorEx leftFront, leftRear, rightFront, rightRear,intake1,intake2,primshooter,secshooter;
    public static Servo lingura,tur1,tur2,floare;
    public static GoBildaPinpointDriver pinpointDriver;
    public static LynxModule controlHub,expansionHub;
    public static void initHardware(HardwareMap hw){
        controlHub = hw.get(LynxModule.class,"Control Hub");
        expansionHub = hw.get(LynxModule.class,"Expansion Hub 1");
        leftFront = hw.get(DcMotorEx.class, "leftFront");
        leftRear = hw.get(DcMotorEx.class, "leftRear");
        rightFront = hw.get(DcMotorEx.class, "rightFront");
        rightRear = hw.get(DcMotorEx.class, "rightRear");
        intake1= hw.get(DcMotorEx.class,"intake1");
        intake2= hw.get(DcMotorEx.class,"intake2");
        primshooter= hw.get(DcMotorEx.class,"primshooter");
        secshooter= hw.get(DcMotorEx.class,"secshooter");
        lingura=hw.get(Servo.class,"lingura");
        floare=hw.get(Servo.class,"floare");
        tur1=hw.get(Servo.class,"tur1");
        //tur2=hw.get(Servo.class,"tur2");
        pinpointDriver = hw.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpointDriver.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpointDriver.setOffsets(DistanceUnit.INCH.fromInches(xOffset),DistanceUnit.INCH.fromInches(yOffset),DistanceUnit.INCH);
        pinpointDriver.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        primshooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        secshooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);
       // secshooter.setDirection(DcMotorSimple.Direction.REVERSE);
        primshooter.setDirection(DcMotorSimple.Direction.REVERSE);
    }
}
