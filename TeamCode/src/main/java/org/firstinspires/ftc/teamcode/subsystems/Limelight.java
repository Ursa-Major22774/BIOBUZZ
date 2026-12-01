package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class Limelight {
    private final Limelight3A limelight;
    private Turret turret;
    public static double Tx;
    public static double Ty;
    public static String Botpose;
    public static int pipeline;
    public static String selectedTarget;

    // Camera Positioning Variables. Rotations in degrees and distances in meters. Perspective of facing robot's front.
    public double LLYaw;
    public double CAMERA_PITCH = -45;
    public double TURRET_TO_CAMERA_OFFSET = 0.008647;
    public double TURRET_RADIUS = 0.1209;
    public double LLFrontOffset;
    public double LLRightOffset;
    public double VERTICAL_OFFSET = 0.102229;

    public Limelight(HardwareMap hardwareMap) {
        turret = new Turret(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        pipeline = 0;
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    public void recordResults() {
        calculateOffsets();
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            Tx = -1;
            Ty = -1;
            Botpose = "Invalid";
        } else if (result.isValid()) {
            Pose3D botpose = result.getBotpose();
            Tx = result.getTx();
            Ty = result.getTy();
            Botpose = botpose.toString();
        }
    }

    public void calculateOffsets() {
        if (turret.getAngleDegrees() != null) {
            LLYaw = turret.getAngleDegrees();
            LLFrontOffset = -((Math.sin(LLYaw) * TURRET_RADIUS) - (Math.sin(LLYaw) * TURRET_TO_CAMERA_OFFSET));
            LLRightOffset = -((Math.cos(LLYaw) * TURRET_RADIUS) - (Math.cos(LLYaw) * TURRET_TO_CAMERA_OFFSET));
        }
    }

    public void updatePipeLines(String preAimTarget) { // | 0 = Top Blue | 1 = Bottom Blue | 2 = Top Red | 3 = Bottom Red |
        //Update limelight pipeline to target the selected pre aim target.
        if (preAimTarget.equals("BLUE_HIGH_Y_CELL")) {
            pipeline = 0;
        } else if (preAimTarget.equals("BLUE_LOW_Y_CELL")) {
            pipeline = 1;
        } else if (preAimTarget.equals("RED_HIGH_Y_CELL")) {
            pipeline = 2;
        } else if (preAimTarget.equals("RED_LOW_Y_CELL")) {
            pipeline = 3;
        }
        limelight.pipelineSwitch(pipeline);
    }
        public double pullTx () {
            return Tx;
        }
        public double pullTy () {
            return Ty;
        }
        public String pullbotpose () {
            return Botpose;
        }
        public double pullYaw(){
            return LLYaw;
        }
        public int pullPipeline() {
            return pipeline;
        }
        public void stop () {
            limelight.stop();
        }
    }
