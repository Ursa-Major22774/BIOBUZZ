package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.resources.PIDFController;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter {
    //PIDF Adjustment Variables for tuning

    public double kp = 450;
    public double ki = 0;
    public double kd = 0;
    public double kf = 21.2;
    public String AdjVar = "kp";
    public double multiplier = .1;
    public double wait = 0;

    //Testing variables

    //Shooting constants
    //max velocity (tick) = 1120
    public static double TICKS_PER_REVOLUTION = 28;
    public double TARGET_VELOCITY = 1080; //90% of maximum for low voltage functionality.
    public static double IDLE_VELOCITY = 335; //~1/3 TARGET

    //Hardware
    private final DcMotorEx flyWheelMotor;

    public Shooter(HardwareMap hardwareMap) {
        flyWheelMotor = hardwareMap.get(DcMotorEx.class, "flyWheelMotor");
        flyWheelMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        flyWheelMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        flyWheelMotor.setPower(0);
        flyWheelMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flyWheelMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
    }

    // TEMP B test: bypass velocity PIDF and cut power on release, even with idle configured.
    public void testFlywheel(boolean held) {
        if (flyWheelMotor.getMode() != DcMotorEx.RunMode.RUN_WITHOUT_ENCODER) {
            flyWheelMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }
        // Apply full motor power only while the test button is held.
        flyWheelMotor.setPower(held ? 1.0 : 0.0);
    }

    // TEMP B test: restore encoder control before the next velocity command.
    public void endFlywheelTest() {
        flyWheelMotor.setPower(0);
        flyWheelMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    public void stop() { //despite the name, motors keep running at idle power.
        flyWheelMotor.setVelocity(IDLE_VELOCITY);
    }

    public void shoot() {
        flyWheelMotor.setVelocity(TARGET_VELOCITY);
    }

    public void flush() {
        flyWheelMotor.setVelocity(-IDLE_VELOCITY);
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
            kp += 1*multiplier;
        }
        if (AdjVar.equals("ki")) {
            ki += 0.1*multiplier;
        }
        if (AdjVar.equals("kd")) {
            kd += 0.1*multiplier;
        }
        if (AdjVar.equals("kf")) {
            kf += 1*multiplier;
        }
        if (AdjVar.equals("Vel")) {
            TARGET_VELOCITY += 1*multiplier;
        }
        if (AdjVar.equals("Multiplier")) {
            if (wait >= 1) {
                multiplier = multiplier * 10;
                wait = 0;
            } else {
                wait += 0.05;
            }
        }
        flyWheelMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
    }

    public void valueAdjustmentNeg() {
        if (AdjVar.equals("kp")) {
            kp -= 1*multiplier;
        }
        if (AdjVar.equals("ki")) {
            ki -= 0.1*multiplier;
        }
        if (AdjVar.equals("kd")) {
            kd -= 0.1*multiplier;
        }
        if (AdjVar.equals("kf")) {
            kf -= 1*multiplier;
        }
        if (AdjVar.equals("Vel")) {
            TARGET_VELOCITY -= 1*multiplier;
        }
        if (AdjVar.equals("Multiplier")) {
            if (wait >= 1) {
                multiplier = multiplier / 10;
                wait = 0;
            } else {
                wait += 0.05;
            }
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
            AdjVar = "Multiplier";
            wait = 0;
        } else if (AdjVar.equals("Multiplier")) {
            AdjVar = "kp";
        }
    }
}
