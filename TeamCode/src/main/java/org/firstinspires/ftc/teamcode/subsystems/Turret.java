package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

public class Turret {
    private final CRServo yawServo;
    private final Servo pitchServo;
    public static double ticksPerTurretDeg = 28; //How many servo ticks it takes to rotate the turret 1 degree.
    public Turret(HardwareMap hardwareMap) {
        yawServo = hardwareMap.get(CRServo.class,"turretLeft");
        yawServo.setPower(0);

        //: 0 = top, 0.77 = bottom.
        pitchServo = hardwareMap.get(Servo.class,"pitchServo");
        pitchServo.setPosition(0);
    }

    public void turretYaw(double targetYaw) {
        yawServo.setPower(0.1);
    }

    public void turretPitch(double targetPitch) {
        pitchServo.setPosition(targetPitch);
    }
}
