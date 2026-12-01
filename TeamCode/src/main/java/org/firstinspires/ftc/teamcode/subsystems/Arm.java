package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Arm {
    public static int ARM_POSITION = 10;
    public static double ARM_POWER = 0.5;
    private final DcMotorEx arm;
    public static double ticks;


    public Arm(HardwareMap hardwareMap) {
        arm = hardwareMap.get(DcMotorEx.class, "arm");
        arm.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        arm.setDirection(DcMotorSimple.Direction.REVERSE);
        arm.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        arm.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        ticks = arm.getMotorType().getTicksPerRev();

    }

    public void ticksperrotation(){
      return arm.getCurrentPosition() / ticks;
    }

    public void raise() {
       // arm.setTargetPosition(ARM_POSITION);
        arm.setTargetPosition(ARM_POSITION);
        arm.setTargetPositionTolerance(1);
        //arm.setPower(ARM_POWER);

    }
    public void lower() {
        arm.setTargetPosition(0);
    }
}

