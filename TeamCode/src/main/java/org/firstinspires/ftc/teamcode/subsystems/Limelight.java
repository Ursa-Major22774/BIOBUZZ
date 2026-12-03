package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class Limelight {
    private final Limelight3A limelight;
    private final Turret turret;

    // Camera Calculation Variables
    public static double Tx; //Horizontal angle offset from LL center.
    public static double Ty; //Vertical angle offset from LL center.
    public static double Ta; //How much of the LL's vision the target takes up.
    public static double DISTANCE_SCALE = 2000; //Used to determine distance using area % decay.
    public static double trueDistance; //Distance from camera to target in a straight line.
    public static double xDistance; //Horizontal distance from turret to target.
    public static double yDistance; //Vertical distance from turret to target.
    public static double turretPitchAngle;
    public static String Botpose;
    public static int LLPipeline;

    // Camera Positioning Variables. Rotations in degrees and distances in meters. Perspective of facing robot's front.
    public double LLYaw;
    public double CAMERA_PITCH = -45;
    public double HORIZONTAL_OFFSET = 0.029749; //Camera has a slight offset from Turret center.
    public double TURRET_RADIUS = 0.1206475; //Distance from Turret center to camera lens
    public double LLFrontOffset; // X Turret - Camera
    public double LLRightOffset; // Y Turret - Camera
    public double VERTICAL_OFFSET = -0.337357; // Z Turret - Camera

    public Limelight(HardwareMap hardwareMap) {
        turret = new Turret(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        LLPipeline = 0;
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    public void recordResults() {
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            Tx = -1;
            Ty = -1;
            Ta = 0;
            Botpose = "Invalid";
            return; //Avoid invalid results in calculations
        } else if (result.isValid()) {
            Pose3D botpose = result.getBotpose();
            Tx = result.getTx();
            Ty = result.getTy();
            Ta = result.getTa();
            Botpose = botpose.toString();
        }
        if (turret.getAngleDegrees()!=null) {
            kinematics();
        }
    }

    //Kinematics
    public void kinematics() {
        calculateOffsets();
        calculateDistances();
        calculateDesiredPitch();
    }
    public void calculateOffsets() {
        if (turret.getAngleDegrees()!=null) {
            LLYaw = turret.getAngleDegrees();
            LLFrontOffset = (Math.sin(Math.toRadians(LLYaw)) * TURRET_RADIUS);
            LLRightOffset = (Math.cos(Math.toRadians(LLYaw)) * TURRET_RADIUS) + HORIZONTAL_OFFSET;
        }
    }
    public void calculateDistances() {
        trueDistance = (DISTANCE_SCALE/Ta); // Cam-Tag in a line.
        xDistance = (trueDistance*Math.cos(Math.toRadians(Ty+CAMERA_PITCH)))+LLFrontOffset; // Turret-Tag Horizontal.
        yDistance = (trueDistance*Math.sin(Math.toRadians(Ty+CAMERA_PITCH)))+VERTICAL_OFFSET; // Turret-Tag Vertical.
    }
    public void calculateDesiredPitch() {
        turretPitchAngle = Math.toDegrees(Math.atan(yDistance/xDistance)); // The angle that the turret top should be raised to.
    }

    //Pipeline tracking
    public void updatePipeLines(String preAimTarget) { // | 0 = Top Blue | 1 = Bottom Blue | 2 = Top Red | 3 = Bottom Red | -1 = You done messed up.
        //Update limelight pipeline to target the selected pre aim target.

        if ("BLUE_HIGH_Y_CELL".equals(preAimTarget)) {
            LLPipeline = 0;
        } else if ("BLUE_LOW_Y_CELL".equals(preAimTarget)) {
            LLPipeline = 1;
        } else if ("RED_HIGH_Y_CELL".equals(preAimTarget)) {
            LLPipeline = 2;
        } else if ("RED_LOW_Y_CELL".equals(preAimTarget)) {
            LLPipeline = 3;
        } else {
            LLPipeline = -1;
            return;
        }
        limelight.pipelineSwitch(LLPipeline);
    }
        public double pullTx () {
            return Tx;
        }
        public double pullTy () {
            return Ty;
        }
        public double pullTa() {
            return Ta;
        }
        public String pullBotpose() {
            return Botpose;
        }
        public int pullPipeline() {
            return LLPipeline;
        }
        public double[] pullDistances() {
            double[] distanceArray = {trueDistance, xDistance, yDistance};
            return distanceArray;
        }
        public double pullPitchAngle() {
            return turretPitchAngle;
        }
        public void stop () {
            limelight.stop();
        }
    }
