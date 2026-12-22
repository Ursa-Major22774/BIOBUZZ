package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.resources.PIDFController;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter {
    //PIDF Adjustment Variables for tuning

    public double kp = 14.3575;
    public double ki = 0.0722;
    public double kd = 0;
    public double kf = 16.205;
    public String AdjVar = "kp";

    //Testing variables

    //Shooting constants
    //max velocity (tick) = 2080
    public static double TICKS_PER_REVOLUTION = 28;
    public double TARGET_VELOCITY = 1664; //80% of maximum for low voltage functionality.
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

    public void stop() { //despite the name, motors keep running at idle power.
        flyWheelMotor.setPower(IDLE_POWER);
    }

    public void shoot() {
        flyWheelMotor.setVelocity(TARGET_VELOCITY);
    }

    public void flush() {
        flyWheelMotor.setPower(-IDLE_POWER);
    }

    public double getMotorPower() {
        double MotorVal;
        MotorVal = flyWheelMotor.getPower();
        return (MotorVal);
    }

    public double getVelocity() {
        return flyWheelMotor.getVelocity();
    }

    /*public double getMaximumVelocity() {
        flyWheelMotor.setPower(1);
        if (maxVelocity < flyWheelMotor.getVelocity()) {
            maxVelocity = flyWheelMotor.getVelocity();
        }
        return maxVelocity;
    }*/

    //PIDF Tuning code. Activate sibling code in TeleOp before running, as well as above variables.

    public void valueAdjustmentPos() {
        if (AdjVar.equals("kp")) {
            kp += 0.0025;
        }
        if (AdjVar.equals("ki")) {
            ki += 0.00005;
        }
        if (AdjVar.equals("kd")) {
            kd += 0.00005;
        }
        if (AdjVar.equals("kf")) {
            kf += 0.0025;
        }
        if (AdjVar.equals("Vel")) {
            TARGET_VELOCITY += 1;
        }
        flyWheelMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
    }

    public void valueAdjustmentNeg() {
        if (AdjVar.equals("kp")) {
            kp -= 0.0025;
        }
        if (AdjVar.equals("ki")) {
            ki -= 0.00005;
        }
        if (AdjVar.equals("kd")) {
            kd -= 0.00005;
        }
        if (AdjVar.equals("kf")) {
            kf -= 0.0025;
        }
        if (AdjVar.equals("Vel")) {
            TARGET_VELOCITY -= 1;
        }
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
            AdjVar = "Vel";
        } else if (AdjVar.equals("Vel")) {
            AdjVar = "kp";
        }
    }
}
