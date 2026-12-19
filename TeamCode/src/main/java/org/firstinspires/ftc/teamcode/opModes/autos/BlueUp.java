package org.firstinspires.ftc.teamcode.opModes.autos;
/* Temporarily Disabled due to referencing discarded systems. Fix once main systems are set.
import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.resources.FieldSideTargetSelector;
import org.firstinspires.ftc.teamcode.resources.FieldTarget;
import org.firstinspires.ftc.teamcode.resources.VisionAim;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@Autonomous*/
public class BlueUp /*extends OpMode*/ { /*
    private Follower follower;
    private Intake intake; //Initialize the intake
    private Transfer transfer; //Initialize the transfer
    private Shooter shooter;
    private Turret turret;
    private Limelight limelight;
    // Reuse the existing vision correction and Y-based target selection from TeleOp.
    // Target coordinates are field positions; the final two values put the pivot 4 inches forward.
    private final VisionAim shotVision = new VisionAim();
    private final FieldSideTargetSelector shotTargets = new FieldSideTargetSelector(
            new FieldTarget("BLUE_LOW_Y_CELL", 84, 59, 4, 0),
            new FieldTarget("BLUE_HIGH_Y_CELL", 84, 85, 4, 0),
            BlueTeleOp.CELL_SPLIT_Y_IN, BlueTeleOp.CELL_SWITCH_HYSTERESIS_IN);
    // Seconds since entering SHOOT, using the existing pathTimer only.
    // Minimum aiming time before feeding; feeding is timer-only.
    public static double SHOOT_AIM_SECONDS = 3.0;
    // Measured flywheel spin-up time. Encoder speed no longer gates the transfer.
    public static double SHOOT_SPINUP_SECONDS = 2.55;
    // Total SHOOT duration, including the initial aiming time. Readiness delays do not extend it.
    public static double SHOOT_END_SECONDS = 5.0;
    // Reverse intake and transfer after garden collection, before driving to shoot.
    public static double GARDEN_FLUSH_SECONDS = 0.2;

    private Timer pathTimer; //Creates a timer
    private double counter = 0;

    // Original initial state: private PathState currentState = PathState.DRIVE_TO_GARDEN;
    private PathState currentState = PathState.SHOOT; //Declaring which state to start with will need to change to SHOOT state

    public enum PathState {
        //declaring each state for the state machine
        SHOOT,
        RETURN_TURRET,
        DRIVE_TO_GARDEN,
        DRIVE_TO_GARDEN_WAIT,
        GARDEN_FLUSH,
        DRIVE_TO_SHOOT,
        DRIVE_TO_SHOOT_WAIT,
        DRIVE_TO_FLOWER,
        DRIVE_TO_FLOWER_WAIT,
        DRIVE_TO_SHOOT_2,
        DRIVE_TO_SHOOT_2_WAIT,
        DRIVE_T0_PARK,
        DRIVE_TO_PARK_WAIT,
        DONE

    }

    PathState pathState;

    //Creating all the poses
    private final PoseFactory poseFactory = PoseFactory.degrees();
    // This auto's own starting pose: inches and degrees, independent of TeleOp's start pose.
    // At 0 degrees the chassis faces field +X. Turret zero still means chassis-forward.
    private final Pose start = poseFactory.of(86.353, 133, 0);
    private final Pose path1 = poseFactory.of(133.1, 133, 0);
    private final Pose point2Start = poseFactory.of(134.1, 133, 0);
    private final Pose point2 = poseFactory.of(94.26, 118.28, 0);
    private final Pose point3 = poseFactory.of(125.63, 98.76, -28.2424);
    private final Pose point4 = poseFactory.of(94.26, 118.28, -28.2227);
    // Original: private final Pose point5 = poseFactory.of(131.05, 46.38, -62.902);
    private final Pose point5 = getParkPose();

    // Shared with Blue TeleOp so editing the park pose also updates its normal start.
    public static Pose getParkPose() {
        return PoseFactory.degrees().of(131.05, 46.38, -62.902);
    }

    //Creating all the paths
    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start); //setting our starting pose
        pathTimer = new Timer(); //Create a new timer
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        limelight = new Limelight(hardwareMap);
        intake.stop();
        transfer.stop();
        shooter.stop();
        turret.stop();
    }

    @Override
    public void start() {
        // Align turret with its forward Sharpie mark before PLAY, as in TeleOp.
        SharedPreferences calibration = hardwareMap.appContext.getSharedPreferences(
                "turret-forward-calibration-v2", Context.MODE_PRIVATE);
        turret.sampleEncoder(intake.getTurretEncoderTicks());
        // Capture the current encoder reading as turret-forward and apply the saved safe limits.
        // This references the turret to the chassis; follower.pose() supplies the field heading.
        turret.referenceStartingForward(calibration.getInt("leftOffset", -14836),
                calibration.getInt("rightOffset", 8489));
        // This call overrides currentState's field initializer. Use SHOOT here for preload-first.
        // Original startup: setState(PathState.DRIVE_TO_GARDEN);
        setState(PathState.SHOOT); //Setting the starting state or case
    }

    private void setState(PathState newState) {
        currentState = newState;
        pathTimer.reset();
        if (newState == PathState.SHOOT) {
            // Auto only: counter is 0 for preloads and 1 for the second shooting visit.
            if (counter == 1) limelight.setPitchServoPosition(0.500);
            // Prepare once on entry, so the timer and vision history can advance during loop().
            follower.hold(follower.pose()); // Hold the chassis once, not every loop.
            shotVision.reset();
            shotTargets.reset(follower.pose().y());
            turret.stop();
            intake.stop();
            transfer.stop();
            shooter.shoot(); // Start spinning on entry, using the same pathTimer as the shot window.
        }
    }

    @Override
    public void loop() {
        //Setting path timer in seconds
        telemetry.addData("Auto timer", pathTimer.seconds());
        telemetry.addData("Current State", currentState);
        follower.update();

        switch (currentState) {
            case SHOOT:
                //Put code to aim the turret and shoot
                double shootSeconds = pathTimer.seconds();
                if (shootSeconds < SHOOT_END_SECONDS) {
                    // Keep commanding flywheel velocity and aiming without blocking path updates.
                    shooter.shoot();
                    aimForShot(); // Keep aiming; feeding below depends only on elapsed time.
                    // Original speed gate kept for reference:
                    // boolean feeding = shootSeconds >= SHOOT_AIM_SECONDS
                    //         && aimedAtTag && shooter.isAtSpeed();
                    // Both delays must finish. Tag detection, settled aim, and speed do not gate feeding.
                    boolean feeding = shootSeconds >= SHOOT_AIM_SECONDS
                            && shootSeconds >= SHOOT_SPINUP_SECONDS;
                    if (feeding) {
                        intake.intake();
                        transfer.transfer();
                    } else {
                        intake.stop();
                        transfer.stop();
                    }
                    telemetry.addData("Shoot", feeding ? "FEEDING - TIMED" : "WAITING FOR AIM / SPIN-UP TIME");
                    // If transfer stays off, these show which feeding condition is still false.
                    telemetry.addData("Feed ready: aim time / spin-up time", "%b / %b",
                            shootSeconds >= SHOOT_AIM_SECONDS,
                            shootSeconds >= SHOOT_SPINUP_SECONDS);
                    telemetry.addData("Turret", turret.getFault() == null
                            ? (turret.isPreAimSettled() ? "SETTLED" : "AIMING") : turret.getFault());
                    telemetry.addData("Vision", limelight.getVisionStatus());
                    telemetry.addData("Flywheel target / actual", "%.0f / %.0f ticks/s",
                            shooter.getTargetVelocity(), shooter.getVelocity());
                    break; // Stay in SHOOT until this timed window ends.
                }
                // End the burst before your counter chooses the next path state.
                intake.stop();
                transfer.stop();
                shooter.stop();
                turret.stop();
                setState(PathState.RETURN_TURRET);
                break;

            case RETURN_TURRET:
                // Auto only: turret zero is chassis-forward, not field heading zero.
                turret.sampleEncoder(intake.getTurretEncoderTicks());
                turret.aimAtDegrees(0);
                telemetry.addData("Turret return", turret.getFault() == null
                        ? "RETURNING FORWARD" : turret.getFault());
                if (!turret.isPreAimSettled() || turret.getFault() != null) break;
                turret.stop();
                // Original counter routing, now run after the turret returns forward.
                if (counter == 0){
                    setState(PathState.DRIVE_TO_GARDEN);
                    counter++;
                } else if (counter == 1) {
                    setState(PathState.DRIVE_TO_FLOWER);
                    counter++;
                }
                break; // Do not fall through and start a path in the same loop.
            case DRIVE_TO_GARDEN:
                intake.intake();
                transfer.transfer();
                follower.follow(path1()); //follow path 1
                setState(PathState.DRIVE_TO_GARDEN_WAIT);
                break;
            case DRIVE_TO_GARDEN_WAIT:
                if (!follower.isBusy() && pathTimer.seconds() >= 3) { //Case is checking that the follower is not busy and moves to next moving state. Make sure the IF statement is in a separate case
                    // Original next state: setState(PathState.DRIVE_TO_SHOOT);
                    // Flush first; setState resets the existing pathTimer for the half-second window.
                    setState(PathState.GARDEN_FLUSH);
                    intake.flush();
                    transfer.flush();
                }
                break;

            case GARDEN_FLUSH:
                if (pathTimer.seconds() < GARDEN_FLUSH_SECONDS) {
                    intake.flush();
                    transfer.flush();
                    telemetry.addData("Collection", "FLUSHING");
                } else {
                    intake.stop();
                    transfer.stop();
                    setState(PathState.DRIVE_TO_SHOOT);
                }
                break;

            case DRIVE_TO_SHOOT:
                intake.stop();
                transfer.stop();
                follower.follow(path2());
                setState(PathState.DRIVE_TO_SHOOT_WAIT);
                break;

            case DRIVE_TO_SHOOT_WAIT:
                if (!follower.isBusy()) {
                    setState(PathState.SHOOT);
                }
                break;

            case DRIVE_TO_FLOWER:
                follower.follow(path3());
                setState(PathState.DRIVE_TO_FLOWER_WAIT);
                intake.intake();
                transfer.transfer();
                break;

            case DRIVE_TO_FLOWER_WAIT:
                if (!follower.isBusy()) {
                    setState(PathState.DRIVE_TO_SHOOT_2);
                }
                break;

            case DRIVE_TO_SHOOT_2:
                intake.stop();
                transfer.stop();
                follower.follow(path4());
                setState(PathState.DRIVE_TO_SHOOT_2_WAIT);
                break;

            case DRIVE_TO_SHOOT_2_WAIT:
                if (!follower.isBusy()){
                setState(PathState.DRIVE_T0_PARK);
                }
                break;

            case DRIVE_T0_PARK:
                    follower.follow(path5());
                    setState(PathState.DRIVE_TO_PARK_WAIT);

                break;

            case DRIVE_TO_PARK_WAIT:
               if (!follower.isBusy()) {
                   setState(PathState.DONE);
               }
                break;

            case DONE:
                //This is the end state
                follower.hold(point5);
                break;
        }
        telemetry.update();
    }

    private boolean aimForShot() {
        // The through-bore encoder uses the intake motor's encoder port.
        turret.sampleEncoder(intake.getTurretEncoderTicks());
        Pose pose = follower.pose();
        // Robot Y chooses the cell and pipeline, regardless of which direction the robot faces.
        FieldTarget target = shotTargets.select(pose.y());
        if (target == null) { turret.stop(); return false; }
        limelight.updatePipeLines(target.name);
        limelight.recordResults();
        Double angle = turret.getAngleDegrees();
        if (angle == null) { turret.stop(); return false; }
        long now = System.currentTimeMillis(); // Camera timestamps, not another state timer.
        shotVision.sample(now, angle, Math.toDegrees(pose.heading()));
        LLResult result = limelight.getAimResult();
        if (result != null) {
            // Match the camera observation to the turret/chassis angles when the image was taken.
            long captureTime = result.getControlHubTimeStamp() - Math.round(
                    result.getCaptureLatency() + result.getTargetingLatency() + result.getParseLatency());
            shotVision.observe(now, captureTime, result.getTimestamp(), result.getTx());
        }
        if (turret.isAutoUnwinding()) {
            // Finish the encoder-controlled unwind before resuming vision; never feed during it.
            turret.continueAutoUnwind();
            return false;
        }
        if (shotVision.active(now)) {
            // A fresh AprilTag observation gets priority and corrects the coarse odometry aim.
            turret.aimAtDegrees(shotVision.bearing(now, Math.toDegrees(pose.heading())));
        } else {
            // Odometry brings the selected AprilTag into view; feeding runs on its own timers.
            // This subtracts the CURRENT chassis heading from the field bearing automatically.
            // The blue auto starts at 0 degrees; no hard-coded turret offset is needed.
            turret.aimAtDegrees(target.relativeBearingDegrees(pose.x(), pose.y(), pose.heading()));
        }
        // Aim status is diagnostic; it does not gate the timed feeding in SHOOT.
        return result != null && shotVision.active(now) && turret.isPreAimSettled()
                && turret.getFault() == null;
    }

    @Override
    public void stop() {
        if (intake != null) intake.stop();
        if (transfer != null) transfer.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.stop();
        if (follower != null) follower.stop();
        if (limelight != null) limelight.stop();
    }


    /* Previous handwritten BlueUp loop, preserved as reference only.
    @Override
    public void loop() {
        //Setting path timer in seconds
        telemetry.addData("Auto timer", pathTimer.seconds());
        telemetry.addData("Current State", currentState);
        follower.update();

        switch (currentState) {
            case DRIVE_TO_GARDEN:
                intake.intake();
                transfer.transfer();
                follower.follow(path1()); //follow path 1
                setState(PathState.DRIVE_TO_GARDEN_WAIT);
                break;
            case DRIVE_TO_GARDEN_WAIT:
                if (!follower.isBusy() && pathTimer.seconds() >= 2) { //Case is checking that the follower is not busy and moves to next moving state. Make sure the IF statement is in a separate case
                    setState(PathState.DRIVE_TO_SHOOT);
                }
                break;

            case DRIVE_TO_SHOOT:
                intake.stop();
                transfer.stop();
                follower.follow(path2());
                setState(PathState.DRIVE_TO_SHOOT_WAIT);
                break;

            case DRIVE_TO_SHOOT_WAIT:
                if (!follower.isBusy()) {
                    setState(PathState.DRIVE_TO_FLOWER);
                }
                break;

            case DRIVE_TO_FLOWER:
                follower.follow(path3());
                setState(PathState.DRIVE_TO_FLOWER_WAIT);
                intake.intake();
                transfer.transfer();
                break;

            case DRIVE_TO_FLOWER_WAIT:
                if (!follower.isBusy() && pathTimer.seconds() >= 2) {
                    setState(PathState.DRIVE_TO_SHOOT_2);
                }
                break;

            case DRIVE_TO_SHOOT_2_WAIT:
                intake.stop();
                transfer.stop();
                follower.follow(path4());
                setState(PathState.DRIVE_T0_PARK);
                break;

            case DRIVE_T0_PARK:
                if (!follower.isBusy() && pathTimer.seconds() >= 2) {
                    setState(PathState.DRIVE_TO_PARK_WAIT);
                }
                break;

            case DRIVE_TO_PARK_WAIT:
                follower.follow(path5());
                setState(PathState.DONE);
                break;

            case DONE:
                //This is the end state
                follower.hold(point5);
                break;
        }

    }
    */
}
