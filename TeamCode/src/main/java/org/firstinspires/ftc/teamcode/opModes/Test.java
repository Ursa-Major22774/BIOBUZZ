package org.firstinspires.ftc.teamcode.opModes;

import android.content.Context;
import android.content.SharedPreferences;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.resources.FieldTarget;
import org.firstinspires.ftc.teamcode.resources.VisionAim;

/** Shared controls for RedTeleOp and BlueTeleOp; not selectable by itself. */
public abstract class Test extends OpMode {
    protected enum Alliance { RED, BLUE }
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Follower follower;
    private Turret turret;
    private Limelight limelight;
    private boolean previousX;
    private boolean previousY;
    private boolean previousA;
    private boolean previousB;
    private boolean fieldReferenceSet;
    private GoBildaPinpointDriver pinpoint;
    private String preAimMessage;
    private Double requestedBearing;
    private String turretControl = "INIT - STOPPED";
    private final VisionAim visionAim = new VisionAim();
    private FieldTarget selectedVisionTarget;
    private SharedPreferences turretCalibration;
    private boolean capturedLeft, capturedRight;
    // Forward-mark distances, with observed direction: LEFT decreases encoder counts.
    private static final int DEFAULT_LEFT_OFFSET = -14836;
    private static final int DEFAULT_RIGHT_OFFSET = 8489;
    private static final double HOOD_POSITION_STEP = 0.01;
    private double hoodPosition;
    private boolean previousHoodIncrease;
    private boolean previousHoodDecrease;

    protected abstract Alliance getAlliance();
    protected Pose getFieldStartPose() { return null; }
    protected String getFieldStartInstructions() { return null; }
    // Called only during INIT when a selectable start pose changes.
    protected void resetFieldStartReference() {
        fieldReferenceSet = false;
        visionAim.reset();
        selectedVisionTarget = null;
    }
    protected FieldTarget getPreAimTarget() { return null; }
    protected void updatePreAimTarget(Pose pose, boolean reset) { }
    protected String getPreAimSelectionRule() { return "Fixed field point"; }

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        shooter.stop();
        intake = new Intake(hardwareMap);
        intake.stop();
        limelight = new Limelight(hardwareMap);
        hoodPosition = limelight.pullPitchServoPosition();
        turret = new Turret(hardwareMap);
        turret.sampleEncoder(intake.getTurretEncoderTicks());
        previousX = false;
        previousY = false;
        previousA = false;
        previousB = gamepad1.b;
        transfer = new Transfer(hardwareMap);
        transfer.stop();
        follower = Constants.create(hardwareMap);
        follower.stop();
        // Ignore v1 calibration, which used the opposite encoder signs.
        turretCalibration = hardwareMap.appContext.getSharedPreferences("turret-forward-calibration-v2", Context.MODE_PRIVATE);
        capturedLeft = capturedRight = false;
        visionAim.reset();
        selectedVisionTarget = null;
        fieldReferenceSet = false;
        if (getFieldStartPose() != null) updatePreAimTarget(getFieldStartPose(), true);
        preAimMessage = getPreAimTarget() == null ? "NO ALLIANCE TARGET CONFIGURED"
                : "INIT: place at known start; field pose sets automatically when READY";
        if (getFieldStartPose() != null) {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        }
        showInitTelemetry();
    }

    @Override
    public void init_loop() {
        shooter.stop();
        turret.stop();
        turret.sampleEncoder(intake.getTurretEncoderTicks());
        captureTurretReference();
        follower.update(); // Only the follower updates the Pinpoint localizer.
        if (!fieldReferenceSet && getFieldStartPose() != null) {
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                follower.setPose(getFieldStartPose());
                fieldReferenceSet = true;
                updatePreAimTarget(getFieldStartPose(), true);
                preAimMessage = "FIELD POSE SET - keep chassis at start until PLAY";
            } else preAimMessage = "WAITING FOR PINPOINT READY - remain still at start";
        }
        updateTargetSelection();
        showInitTelemetry();
    }

    @Override
    public void start() {
        shooter.idle();
        previousHoodIncrease = gamepad1.right_bumper;
        previousHoodDecrease = gamepad1.x;
        // Require a new button press after PLAY to capture an endpoint.
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        previousA = gamepad1.a;
        previousB = gamepad1.b;
        turret.sampleEncoder(intake.getTurretEncoderTicks());
        turret.referenceStartingForward(
                turretCalibration.getInt("leftOffset", DEFAULT_LEFT_OFFSET),
                turretCalibration.getInt("rightOffset", DEFAULT_RIGHT_OFFSET));
    }

    @Override
    public void loop() {
        turret.sampleEncoder(intake.getTurretEncoderTicks());
        boolean turretLeft = gamepad1.dpad_left;
        boolean turretRight = gamepad1.dpad_right;
        boolean setup = gamepad1.left_bumper;
        captureTurretReference();
        // Capture only while stopped, on a button edge. Limits last for this run.
        boolean captureLeft = setup && !turretLeft && !turretRight
                && gamepad1.x && !previousX && !gamepad1.y && !gamepad1.a && !gamepad1.b;
        boolean captureRight = setup && !turretLeft && !turretRight
                && gamepad1.y && !previousY && !gamepad1.x && !gamepad1.a && !gamepad1.b;
        if (captureLeft) turret.saveLeftLimit();
        if (captureRight) turret.saveRightLimit();
        capturedLeft |= captureLeft;
        capturedRight |= captureRight;
        if (capturedLeft && capturedRight && turret.limitsReady()
                && turret.getForwardReferenceTicks() != null) {
            long leftOffset = (long) turret.getLeftLimit() - turret.getForwardReferenceTicks();
            long rightOffset = (long) turret.getRightLimit() - turret.getForwardReferenceTicks();
            if (Math.abs(leftOffset) <= Integer.MAX_VALUE && Math.abs(rightOffset) <= Integer.MAX_VALUE
                    && leftOffset * rightOffset < 0) {
                turretCalibration.edit().putInt("leftOffset", (int) leftOffset)
                        .putInt("rightOffset", (int) rightOffset).apply();
                capturedLeft = capturedRight = false;
            }
        }
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        boolean flushing = gamepad1.dpad_down;
        boolean shooting = gamepad1.right_trigger > 0.1 && !flushing;
        boolean collecting = gamepad1.left_trigger > 0.1;

        // Preserve original stick signs and shooting turn-speed reduction.
        double turnMultiplier = shooting ? 0.333 : 1.0;
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                -gamepad1.right_stick_x * turnMultiplier);
        follower.update();
        updateTargetSelection();
        if (turret.getAngleDegrees() != null) limelight.implantTurretAngle(turret.getAngleDegrees());
        limelight.recordResults();
        requestedBearing = null;
        if (flushing) {
            visionAim.reset();
            turretControl = "FLUSH - STOPPED";
            turret.stop();
        } else if (turretLeft || turretRight || setup) {
            visionAim.reset();
            // D-pad and setup always override either automatic aiming mode.
            turretControl = setup ? "SETUP JOG" : turretLeft || turretRight
                    ? "D-PAD MANUAL OVERRIDE" : "STOPPED";
            turret.manual(turretLeft, turretRight, setup);
        } else {
            turretControl = "AUTO AIM";
            updatePreAim();
        }

        // Flush takes priority; each mechanism gets one request per loop.
        if (flushing) {
            shooter.stop();
            intake.flush();
            transfer.flush();
        } else {
            if (shooting) shooter.shoot();
            else shooter.idle();

            // Preserve manual feeding: LT runs intake and transfer together.
            if (collecting) {
                intake.intake();
                transfer.transfer();
            } else {
                intake.stop();
                transfer.stop();
            }
        }

        updateManualHood(setup);

        telemetry.addData("Alliance", getAlliance());
        showPreAimTelemetry();
        showVisionDetectionTelemetry();
        telemetry.addData("Flywheel", flushing ? "OFF (flush)" : shooting ? "SHOOT" : "IDLE");
        telemetry.addData("Flywheel target / actual", "%.0f / %.0f ticks/s",
                shooter.getTargetVelocity(), shooter.getVelocity());
        if (shooting) telemetry.addData("Flywheel speed", shooter.isAtSpeed() ? "READY" : "SPINNING UP / RECOVERING");
        telemetry.addData("Intake / transfer", flushing ? "REVERSE" : collecting ? "FORWARD" : "OFF");
        telemetry.addData("Hood position", "%.3f | RB up / X down", hoodPosition);
        Pose shotPose = follower.pose();
        telemetry.addData("Shot robot X / Y", "%.1f / %.1f in", shotPose.x(), shotPose.y());
        if (setup) showSetupTelemetry();
        telemetry.update();

        if (gamepad1.y && !setup){
            transfer.extend();
        }
        if (gamepad1.a && !setup){
            transfer.retract();
        }


    }

    private void updateManualHood(boolean setup) {
        boolean increase = gamepad1.right_bumper;
        boolean decrease = gamepad1.x;
        double previousPosition = hoodPosition;
        if (!setup && increase != decrease) {
            // Decreasing servo position raises this rack-driven hood.
            if (increase && !previousHoodIncrease) hoodPosition -= HOOD_POSITION_STEP;
            if (decrease && !previousHoodDecrease) hoodPosition += HOOD_POSITION_STEP;
        }
        hoodPosition = Math.max(0, Math.min(0.770, hoodPosition));
        if (hoodPosition != previousPosition) limelight.setPitchServoPosition(hoodPosition);
        previousHoodIncrease = increase;
        previousHoodDecrease = decrease;
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (shooter != null) shooter.stop();
        if (intake != null) intake.stop();
        if (transfer != null) transfer.stop();
        if (follower != null) follower.stop();
        if (limelight != null) limelight.stop();
    }
    private void showInitTelemetry() {
        telemetry.addData("Alliance", getAlliance());
        telemetry.addData("Field reference", fieldReferenceSet ? "SET" : "WAITING FOR PINPOINT");
        telemetry.addData("Pinpoint", pinpoint == null ? "NOT CONFIGURED" : pinpoint.getDeviceStatus());
        Pose start = getFieldStartPose();
        if (getFieldStartInstructions() != null) telemetry.addLine(getFieldStartInstructions());
        if (start != null) telemetry.addData("Place at X / Y / heading", "%.0f / %.0f / %.0f deg",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addLine("Align turret FORWARD mark; keep chassis still until PLAY");
        telemetry.addLine("PLAY: auto vision / odo aim | LB: setup / stop");
        telemetry.addData("Flywheel", "OFF");
        showVisionDetectionTelemetry();
        if (gamepad1.left_bumper) showSetupTelemetry();
        telemetry.update();
    }

    private void showVisionDetectionTelemetry() {
        int pipeline = limelight.pullPipeline();
        telemetry.addData("Limelight pipeline", pipeline < 0 ? "WAITING FOR DATA" : pipeline);
        telemetry.addData("AprilTag detected", limelight.pullAprilTagStatus());
    }

    private void showSetupTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Robot X / Y / heading", "%.1f / %.1f / %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Encoder / LEFT / RIGHT", "%s / %s / %s",
                turret.getEncoderTicks(), turret.getLeftLimit(), turret.getRightLimit());
        telemetry.addData("Forward count / angle", "%s / %s",
                turret.getForwardReferenceTicks(), turret.getAngleDegrees());
        telemetry.addData("Turret power", "%.2f", turret.getPower());
        telemetry.addData("Pipeline requested / returned", "%d / %d",
                limelight.getRequestedPipeline(), limelight.pullPipeline());
        telemetry.addData("Vision", limelight.getVisionStatus());
        telemetry.addData("Tx", "%.1f deg", limelight.pullTx());
        telemetry.addData("Flywheel MOTOR RPM", "%.0f", shooter.getMotorRpm());
        telemetry.addData("Flywheel PIDF", "%.2f / %.2f / %.2f / %.2f",
                Shooter.VELOCITY_P, Shooter.VELOCITY_I, Shooter.VELOCITY_D, Shooter.VELOCITY_F);
        telemetry.addLine("LB + D-pad: jog | release D-pad, LB + X: LEFT / Y: RIGHT");
    }

    private void captureTurretReference() {
        if (gamepad1.left_bumper && !gamepad1.dpad_left && !gamepad1.dpad_right
                && !gamepad1.x && !gamepad1.y) {
            if (gamepad1.a && !previousA && !gamepad1.b) turret.referenceLeft();
            if (gamepad1.b && !previousB && !gamepad1.a) turret.referenceForward();
        }
        previousA = gamepad1.a;
        previousB = gamepad1.b;
    }

    private void updatePreAim() {
        FieldTarget target = getPreAimTarget();
        if (target == null || !fieldReferenceSet || pinpoint == null
                || pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            turret.stop();
            visionAim.reset();
            preAimMessage = target == null ? "NO ALLIANCE TARGET CONFIGURED"
                    : !fieldReferenceSet ? "BLOCKED - wait for automatic field reference during INIT"
                    : "BLOCKED - PINPOINT NOT READY";
            return;
        }
        Pose pose = follower.pose();
        Double angle = turret.getAngleDegrees();
        long now = System.currentTimeMillis();
        if (turret.isAutoUnwinding()) {
            // The chosen legal encoder target owns the turn; vision resumes after completion.
            turret.continueAutoUnwind();
            requestedBearing = turret.getAimTargetDegrees();
            if (!turret.isAutoUnwinding() && turret.getFault() == null) {
                visionAim.beginReacquisition(now);
                preAimMessage = "UNWIND DONE - REACQUIRING LIMELIGHT";
            } else preAimMessage = "FINISHING 360 UNWIND";
            return;
        }
        LLResult scene = limelight.getSceneResult();
        if (scene != null) {
            visionAim.reportDetection(now, scene.getTimestamp(), !scene.getFiducialResults().isEmpty());
        }
        if (angle != null) {
            visionAim.sample(now, angle, Math.toDegrees(pose.heading()));
            LLResult result = limelight.getAimResult();
            if (result != null) {
                long captureTime = result.getControlHubTimeStamp() - Math.round(
                        result.getCaptureLatency() + result.getTargetingLatency() + result.getParseLatency());
                visionAim.observe(now, captureTime, result.getTimestamp(), result.getTx());
            }
        }
        if (visionAim.active(now)) {
            requestedBearing = visionAim.bearing(now, Math.toDegrees(pose.heading()));
            turret.aimAtDegrees(requestedBearing);
            preAimMessage = "LIMELIGHT AIM";
        } else if (visionAim.noTagConfirmed(now)) {
            requestedBearing = target.relativeBearingDegrees(pose.x(), pose.y(), pose.heading());
            turret.aimAtDegrees(requestedBearing);
            preAimMessage = "ODOMETRY - NO TAG CONFIRMED";
        } else {
            turret.stop();
            preAimMessage = "HOLD - WAITING FOR VISION / LOSS CONFIRMATION";
        }
    }

    private void updateTargetSelection() {
        if (fieldReferenceSet && pinpoint != null
                && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            updatePreAimTarget(follower.pose(), false);
        }
        FieldTarget target = getPreAimTarget();
        if (target != selectedVisionTarget) {
            visionAim.reset();
            turret.stop(); // A different CELL must not inherit the old CELL's unwind target.
            selectedVisionTarget = target;
        }
        limelight.updatePipeLines(target == null ? null : target.name);
    }

    private void showPreAimTelemetry() {
        FieldTarget target = getPreAimTarget();
        telemetry.addData("Target", target == null ? "NONE" : target.name);
        telemetry.addData("Localization", !fieldReferenceSet ? "FIELD REFERENCE NOT SET"
                : pinpoint == null ? "NOT CONFIGURED" : pinpoint.getDeviceStatus());
        telemetry.addData("Aim", "AUTO AIM".equals(turretControl)
                ? preAimMessage : turretControl);
        telemetry.addData("Turret", turret.getStatus());
        if (turret.getFault() != null) telemetry.addData("FAULT", turret.getFault());
    }
}
