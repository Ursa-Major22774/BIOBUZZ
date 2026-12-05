package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class Limelight {
    // Fixed hood setting: 0.000 = top, 0.770 = bottom. Edit, rebuild, and deploy.
    public static final double PITCH_SERVO_POSITION = 0.25;
    private final Limelight3A limelight;
    private final Servo pitchServo;
    private LLResult latest;
    private LLResult scene;
    private int requestedPipeline = -1;
    private int sentPipeline = -1;
    private long switchTime;
    private long lastSwitchAttempt;
    private String visionStatus = "WAITING FOR TARGET";

    // Camera Calculation Variables
    public static double Tx; //Horizontal angle offset from LL center.
    public static double Ty; //Vertical angle offset from LL center.
    public static double Ta; //How much of the LL's vision the target takes up.
    public static double DISTANCE_SCALE = 2.106906; //Used to determine distance using area % decay.
    public static double trueDistance; //Distance from camera to target in a straight line.
    public static double xDistance; //Horizontal distance from turret to target.
    public static final double yDistance = 1.1938; //Vertical distance from turret to target.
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
    public double VERTICAL_OFFSET = -0.337357 - 0.254; // Z Turret - Camera (-Dist from target to goal entrance)

    public Limelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        LLPipeline = -1;
        limelight.setPollRateHz(100);
        limelight.start();
        pitchServo = hardwareMap.get(Servo.class, "pitchServo");
        holdPitchPosition();
    }

    public void recordResults() {
        LLResult result = limelight.getLatestResult();
        latest = null;
        scene = null;
        Tx = Ty = Double.NaN;
        Ta = 0;
        Botpose = "Unavailable";
        trueDistance = xDistance = turretPitchAngle = Double.NaN;
        if (result == null) { visionStatus = "NO RESULT"; return; }
        if (requestedPipeline < 0 || sentPipeline != requestedPipeline
                || result.getPipelineIndex() != requestedPipeline) {
            visionStatus = "WAITING FOR MATCHING PIPELINE"; return;
        }
        double latency = result.getCaptureLatency() + result.getTargetingLatency() + result.getParseLatency();
        long age = result.getStaleness();
        if (!Double.isFinite(latency) || latency < 0 || age < 0 || age + latency > 200
                || result.getControlHubTimeStamp() - latency <= switchTime) {
            visionStatus = "STALE / PRE-SWITCH FRAME"; return;
        }
        scene = result;
        if (!result.isValid() || result.getFiducialResults().isEmpty()
                || !Double.isFinite(result.getTx()) || !Double.isFinite(result.getTy())
                || !Double.isFinite(result.getTa()) || result.getTa() <= 0) {
            visionStatus = "NO VALID APRILTAG"; return;
        }
        latest = result;
        Tx = result.getTx(); Ty = result.getTy(); Ta = result.getTa();
        Pose3D botpose = result.getBotpose();
        Botpose = botpose == null ? "Unavailable" : botpose.toString();
        visionStatus = "VALID - PIPELINE FILTERS MUST MATCH CELL";
        kinematics();
    }

    public LLResult getAimResult() { return latest; }
    /** Fresh result from the selected pipeline, including frames with no tags. */
    public LLResult getSceneResult() { return scene; }
    public String getVisionStatus() { return visionStatus; }
    public int getRequestedPipeline() { return requestedPipeline; }
    public int getResultPipeline() { return latest == null ? -1 : latest.getPipelineIndex(); }

    //Kinematics
    public void kinematics() {
        calculateOffsets();
        calculateDistances();
        calculateDesiredPitch();
    }
    public void calculateOffsets() {
        LLFrontOffset = (Math.sin(Math.toRadians(LLYaw)) * TURRET_RADIUS);
        LLRightOffset = (Math.cos(Math.toRadians(LLYaw)) * TURRET_RADIUS) + HORIZONTAL_OFFSET;
    }
    public void calculateDistances() {
        trueDistance = (DISTANCE_SCALE/Ta); // Cam-Tag in a line in meters.
        xDistance = (trueDistance*Math.cos(Math.toRadians(Ty+CAMERA_PITCH)))+LLFrontOffset; // Turret-Tag Horizontal.
        // yDistance is the team's fixed vertical separation; do not overwrite it from vision.
    }
    public void calculateDesiredPitch() {
        turretPitchAngle = Math.toDegrees(Math.atan2(yDistance, xDistance)); // Diagnostic estimate, not ballistic pitch control.
    }

    //Pipeline tracking
    public void updatePipeLines(String preAimTarget) { // Front/audience = lower Y; back = higher Y.
        //Update limelight pipeline to target the selected pre aim target.

        if ("BLUE_HIGH_Y_CELL".equals(preAimTarget)) {
            requestedPipeline = 0;
        } else if ("BLUE_LOW_Y_CELL".equals(preAimTarget)) {
            requestedPipeline = 1;
        } else if ("RED_HIGH_Y_CELL".equals(preAimTarget)) {
            requestedPipeline = 3;
        } else if ("RED_LOW_Y_CELL".equals(preAimTarget)) {
            requestedPipeline = 2;
        } else {
            requestedPipeline = -1;
            latest = null;
            return;
        }
        LLPipeline = requestedPipeline;
        long now = System.currentTimeMillis();
        LLResult reported = limelight.getLatestResult();
        boolean acknowledged = reported != null && reported.getStaleness() >= 0
                && reported.getStaleness() <= 500 && reported.getPipelineIndex() == requestedPipeline;
        // A successful HTTP request is not proof that the camera is running that pipeline.
        // Retry at most once per second until fresh results acknowledge the requested index.
        if ((sentPipeline != requestedPipeline || !acknowledged) && now - lastSwitchAttempt >= 1000) {
            latest = null;
            lastSwitchAttempt = now;
            if (limelight.pipelineSwitch(requestedPipeline)) {
                sentPipeline = requestedPipeline;
                switchTime = System.currentTimeMillis();
            } else visionStatus = "PIPELINE REQUEST FAILED - RETRYING";
        }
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
            LLResult result = limelight.getLatestResult();
            return result == null ? -1 : result.getPipelineIndex();
        }
        /** Raw detection status, independent of whether the frame is accepted for aiming. */
        public String pullAprilTagStatus() {
            LLResult result = limelight.getLatestResult();
            if (result == null) return "NO DATA";
            long age = result.getStaleness();
            if (age < 0 || age > 200) return "NO - STALE DATA";
            return result.isValid() && !result.getFiducialResults().isEmpty() ? "YES" : "NO";
        }
        public double[] pullDistances() {
            double[] distanceArray = {trueDistance, xDistance, yDistance};
            return distanceArray;
        }
        public double pullPitchAngle() {
            return turretPitchAngle;
        }
        public double pullPitchServoPosition() {
            return pitchServo.getPosition();
        }
        public void implantTurretAngle(double turretAngle) {
            LLYaw = turretAngle;
        }
        public double requestAdjustment() {
            return latest == null ? Double.NaN : LLYaw + Tx;
        }
        public void setPitchServo (double pitch) {
            if (Double.isFinite(pitch)) setPitchServoPosition(pitch/160);
        }
        /** Command normalized servo position; rack geometry must be measured separately. */
        public void setPitchServoPosition(double position) {
            if (Double.isFinite(position)) pitchServo.setPosition(Math.max(0, Math.min(0.770, position)));
        }
        public void holdPitchPosition() {
            setPitchServoPosition(PITCH_SERVO_POSITION);
        }
        public void stop () {
            limelight.stop();
        }
    }
