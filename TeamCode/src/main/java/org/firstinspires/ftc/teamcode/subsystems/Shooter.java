package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.resources.PIDFController;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter {
    //PIDF Adjustment Variables for tuning

    public double kp = 0;
    public double ki = 0;
    public double kd = 0;
    public double kf = 0;
    public String AdjVar = "kp";

    //Testing variables
    public double currentVelocity = 0;
    public double maxVelocity = 0;

    //Shooting constants
    public static double TICKS_PER_REVOLUTION = 28;
    public static double TARGET_VELOCITY = 10000;
    public static double IDLE_POWER = 0.333;

    //Hardware
    private final DcMotorEx flyWheelMotor;

    public Shooter(HardwareMap hardwareMap) {
        flyWheelMotor = hardwareMap.get(DcMotorEx.class, "flyWheelMotor");
        flyWheelMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        flyWheelMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        flyWheelMotor.setPower(0);
        flyWheelMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flyWheelMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
    }

    public void flatShoot() { //just sets the motors to run at full power.
        flyWheelMotor.setPower(1);
        currentVelocity = flyWheelMotor.getVelocity();
        if (currentVelocity > maxVelocity) {
            maxVelocity = currentVelocity;
        }
    }

    public void stop() { //despite the name, motors keep running at idle power.
        flyWheelMotor.setVelocity(IDLE_POWER);
    }

    public void shoot() {
    }

    public double getMotorPower() {
        double MotorVal;
        MotorVal = flyWheelMotor.getPower();
        return (MotorVal);
    }

    //PIDF Tuning code. Activate sibling code in TeleOp before running, as well as above variables.
    //Originally for position-based PIDF. May require rewrites.

    public void valueAdjustmentPos() {
        if (AdjVar.equals("kp")) {
            kp += 0.00005;
        }
        if (AdjVar.equals("ki")) {
            ki += 0.00005;
        }
        if (AdjVar.equals("kd")) {
            kd += 0.00005;
        }
        if (AdjVar.equals("kf")) {
            kf += 0.00005;
        }
        /*if (AdjVar.equals("Pos")) {
            TargetPos += 1;
        }*/
        flyWheelMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
    }

    public void valueAdjustmentNeg() {
        if (AdjVar.equals("kp")) {
            kp -= 0.00005;
        }
        if (AdjVar.equals("ki")) {
            ki -= 0.00005;
        }
        if (AdjVar.equals("kd")) {
            kd -= 0.00005;
        }
        if (AdjVar.equals("kf")) {
            kf -= 0.00005;
        }
        /*if (AdjVar.equals("Pos")) {
            TargetPos += 1;
        }*/
        flyWheelMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
    }

    public void targetAdjustment() {
        if (AdjVar.equals("kp")) {
            AdjVar = "ki";
        } else if (AdjVar.equals("ki")) {
            AdjVar = "kd";
        } else if (AdjVar.equals("kd")) {
            AdjVar = "kf";
        } else if (AdjVar.equals("kf")) {
            AdjVar = "kp";
        }
    }
}
