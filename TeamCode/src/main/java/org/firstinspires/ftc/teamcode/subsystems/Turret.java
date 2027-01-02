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
import com.sun.tools.javac.tree.DCTree;

public class Turret {
    //Turret
    private final CRServo yawServoLeft;
    private final CRServo yawServoRight;
    private final DcMotorEx yawEncoder;
    private final PIDController yawPID;
    private final double kS = 0.04;
    private final Servo pitchServo;
    private final double ticksPerTurretDeg = 62.36111; //Estimated servo ticks it takes to rotate the turret 1 degree.
    private final double turretMaxDeg = -280; //turret safe extremes. going beyond these results in strangling.
    private final double turretMinDeg = 115; //measured with aligned gear & back black lines.

    //Limelight
    public double Tx; //Horizontal angle offset from LL center.
    public double Ty; //Vertical angle offset from LL center.
    public double Ta; //How much of the LL's vision the target takes up.
    // Show unfiltered target area on the Driver Hub so small changes are visible during tuning.
    public double rawTa = Double.NaN;
    private final double fluxTolerance = 0.1; //Difference that must be exceeded before changing LL variables
    private double trueDistance; //Distance from camera to target in a straight line.
    private final Limelight3A limelight;
    private int LLPipeline;
    private final double DISTANCE_SCALE = 2.106906; //Used to determine distance using area % decay.
    public Turret(HardwareMap hardwareMap) {
        //Yaw PID
        final double kp = 0.00015;final double ki = 0;final double kd = 0;
        yawPID = new PIDController(kp,ki,kd);
        yawEncoder = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        yawEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        yawEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        yawServoLeft = hardwareMap.get(CRServo.class,"turretLeft");
        yawServoLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        yawServoLeft.setPower(0);
        yawServoRight = hardwareMap.get(CRServo.class, "turretRight");
        yawServoRight.setDirection(DcMotorSimple.Direction.REVERSE);
        yawServoRight.setPower(0);

        //: 0 = top, 0.77 = bottom.
        pitchServo = hardwareMap.get(Servo.class,"pitchServo");
        pitchServo.setPosition(0);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        LLPipeline = 0; // Pipelines: BH:0 | BL:1 | RH:2 | RL:3 BH and RH is audience Side
        limelight.pipelineSwitch(LLPipeline);
        limelight.start();
    }

    public void recordResults() { //Limelight records values. Does not change them if differences would be too small.
        LLResult result = limelight.getLatestResult();
        rawTa = result != null && result.isValid() ? result.getTa() : Double.NaN;
        if (result == null) {
            Tx = 0;
            Ty = 0;
            Ta = 0;
        } else {
            double TxRes = result.getTx();
            double TyRes = result.getTy();
            double TaRes = result.getTa();
            if (Math.abs(TxRes - Tx) >= fluxTolerance) {
                Tx = TxRes;
            } else if (Tx >= fluxTolerance) { //sets Tx to 0 if it's below fluxTolerance to avoid jitter.
                Tx = 0;
            }
            if (Math.abs(TyRes - Ty) >= fluxTolerance) {
                Ty = TyRes;
            }
            if (Math.abs(TaRes - Ta) >= fluxTolerance) {
                Ta = TaRes;
            }
        }
    }

    public double autoYaw() {
        return ((yawEncoder.getCurrentPosition()/ticksPerTurretDeg)-Tx);
    }


    public double checkTurretYaw(double targetYaw) { //wraps an angle around turret min/max, outputs another
        if (targetYaw <= turretMaxDeg) {
            targetYaw = turretMinDeg+(targetYaw-turretMaxDeg);
        } else if (targetYaw >= turretMinDeg) {
            targetYaw = turretMaxDeg+(targetYaw-turretMinDeg);
        }
        return targetYaw;
    }

    public void setTurretYaw(double targetYaw) { //sets the turrret's yaw to a requested angle
        double targetPos = targetYaw*ticksPerTurretDeg;
        double servoPower = yawPID.calculate(targetPos,(targetPos-yawEncoder.getCurrentPosition()));
        servoPower += kS*Math.signum(servoPower);
        yawServoLeft.setPower(servoPower);
        yawServoRight.setPower(servoPower);
    }

    public void turretPitch(double targetPitch) {
        pitchServo.setPosition(targetPitch);
    }

    public void calculateDistances() {
        trueDistance = (DISTANCE_SCALE / Ta); // Cam-Tag in a line in meters.
    }

    public double pullCurrentPosition() { //data
        return yawEncoder.getCurrentPosition();
    }
    public double pullServoPower(double targetYaw) { //testing
        double targetPos = targetYaw*ticksPerTurretDeg;
        double servoPower = yawPID.calculate(targetPos,(targetPos-yawEncoder.getCurrentPosition()));
        servoPower += kS*Math.signum(servoPower);
        return servoPower;
    }
}
