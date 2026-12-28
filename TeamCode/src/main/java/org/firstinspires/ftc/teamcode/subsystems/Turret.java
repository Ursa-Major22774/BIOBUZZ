package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.controllers.PIDController;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Turret {
    //Turret
    private final CRServo yawServo;
    private final DcMotorEx yawEncoder;
    private final PIDController yawPID;
    private final Servo pitchServo;
    public static double ticksPerTurretDeg = 56; //How many servo ticks it takes to rotate the turret 1 degree.

    //Yaw PID
    private final double kp = 0.000125;
    private final double ki = 0;
    private final double kd = 0;

    //Limelight
    public static double Tx; //Horizontal angle offset from LL center.
    public static double Ty; //Vertical angle offset from LL center.
    public static double Ta; //How much of the LL's vision the target takes up.
    public double trueDistance; //Distance from camera to target in a straight line.
    private final Limelight3A limelight;
    public static int LLPipeline;
    public static double DISTANCE_SCALE = 2.106906; //Used to determine distance using area % decay.
    public Turret(HardwareMap hardwareMap) {
        yawPID = new PIDController(kp,ki,kd);
        yawEncoder = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        yawEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        yawEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        yawServo = hardwareMap.get(CRServo.class,"turretLeft");
        yawServo.setDirection(DcMotorSimple.Direction.REVERSE);
        yawServo.setPower(0);

        //: 0 = top, 0.77 = bottom.
        pitchServo = hardwareMap.get(Servo.class,"pitchServo");
        pitchServo.setPosition(0);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        LLPipeline = 1; // Pipelines: BH:0 | BL:1 | RH:2 | RL:3
        limelight.pipelineSwitch(LLPipeline);
        limelight.start();
    }

    public void recordResults() {
        LLResult result = limelight.getLatestResult();
        Tx = result.getTx();
        Ty = result.getTy();
        Ta = result.getTa();
    }

    public void turretYaw(double targetYaw) {
        double targetPos = targetYaw*ticksPerTurretDeg;
        double servoPower = yawPID.calculate(targetPos,(targetPos-yawEncoder.getCurrentPosition()));
        yawServo.setPower(servoPower);
    }

    public void turretPitch(double targetPitch) {
        pitchServo.setPosition(targetPitch);
    }

    public void calculateDistances() {
        trueDistance = (DISTANCE_SCALE / Ta); // Cam-Tag in a line in meters.
    }

    public double pullCurrentPosition() {
        return yawEncoder.getCurrentPosition();
    }
    public double pullServoPower(double targetYaw) {
        double targetPos = targetYaw * ticksPerTurretDeg;
        double servoPower = yawPID.calculate(targetPos,(targetPos-yawEncoder.getCurrentPosition()));
        return servoPower;
    }
}
