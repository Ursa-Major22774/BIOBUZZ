package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.ColorSensor; //considering putting cs code in here

public class Transfer {

    private final DcMotorEx transferMotor;
    private CRServo flowerRamp;

    public void extend() {
        flowerRamp.setPower(0.5);
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() <= 0.85){

        }
        flowerRamp.setPower(0);

    }
    public void retract() {
        flowerRamp.setPower(-0.5);
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() <= 0.85){

        }
        flowerRamp.setPower(0);
    }
    public static double TRANSFER_POWER = 1;
    public Transfer(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.get(DcMotorEx.class,"transferMotor");
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flowerRamp = hardwareMap.get(CRServo.class, "FlowerRamp");
    }

    public void transfer() {
        transferMotor.setPower(0.85*TRANSFER_POWER);
    }
    public void flush() {
        transferMotor.setPower(-0.75*TRANSFER_POWER);
    }
    public void stop() {
        transferMotor.setPower(0);
    }
}