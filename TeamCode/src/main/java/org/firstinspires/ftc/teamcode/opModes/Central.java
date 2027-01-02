package org.firstinspires.ftc.teamcode.opModes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

//Controls shared across all opmodes. Extend alongside other opmodes.
public abstract class Central extends OpMode {
    //Initializations
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    // TEMP B test: keep the motor off after release until RT or flush resumes normal control.
    private boolean flywheelTest;
    private Follower follower;
    private Turret turret;

    //Control
    double TurningMult = 1;
    double turretPitch = 0;
    double turretYaw = 0;

    @Override
    public void init() {

        follower = Constants.create(hardwareMap); //PedroPathing follower setup

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);

        //telemetry.addData("Alliance:", super.alliance);
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    private boolean previousTuningX;

    @Override
    public void start() {
        // Ignore X if it was already held when PLAY was pressed.
        previousTuningX = gamepad1.x;
        turretYaw = 0;
        //arm.closeGate();
        //arm.zero();
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y; //drive train updates each loop
        double lateral = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x * TurningMult; //adjusts turning rate based on if shooting or not
        follower.manual(forward, lateral, turn);
        follower.update();

        //Control Triggers
        boolean shooterTriggered = (gamepad1.right_trigger > 0.1);
        boolean intakingTriggered = (gamepad1.left_trigger > 0.1);
        boolean flushingTriggered = (gamepad1.dpad_down && !(shooterTriggered || intakingTriggered));


        //Preferred control map once finalized: LT for intake, RT for shooter, down arrow for ball flush, standard movement controls, Y for arm trim up, A for arm trim down.
        if (intakingTriggered) {
            intake.intake();
            transfer.transfer();
            telemetry.addData("Intake:", "Triggered");
        } else {
            intake.stop();
            transfer.stop();
            telemetry.addData("Intake:", "Stopped");
        }
        // TEMP B test: only B commands direct power. Restore velocity mode before RT or flush.
        if (gamepad1.b && !gamepad1.dpad_down) {
            flywheelTest = true;
        } else if (flywheelTest && (shooterTriggered || flushingTriggered)) {
            shooter.endFlywheelTest();
            flywheelTest = false;
        }
        if (flywheelTest) {
            TurningMult = 1;
            shooter.testFlywheel(gamepad1.b && !gamepad1.dpad_down);
            telemetry.addData("Flywheel test", gamepad1.b && !gamepad1.dpad_down ? "100% POWER" : "OFF");
        } else if (shooterTriggered) {
            //open gate here
            TurningMult = 0.333;
            shooter.shoot();
            // Keep RT flywheel-only for tuning. LT still runs the intake and transfer.
            // transfer.transfer();
            telemetry.addData("Shooter:", "Triggered");
        } else {
            //close gate here
            TurningMult = 1;
            shooter.stop();
            telemetry.addData("Shooter:", "Stopped");
        }

        if (flushingTriggered) {
            //open gate here(?)
            shooter.flush();
            transfer.flush();
            intake.flush();
        }

        turret.recordResults();
        turret.calculateDistances();

        //Telemetry:
        showPositionTelemetry();
        showLimeLightTelemetry();
        runTestingCode();
        telemetry.update();
    }

    //Telemetry Groups:
    //Call from loop when the data would be relevant.
    public void showPositionTelemetry() {
        telemetry.addLine("/// ROBOT POSITIONING ///");
        Pose currentPose = follower.pose();
        telemetry.addData("Bot X Pos:",currentPose.x());
        telemetry.addData("Bot Y Pos:",currentPose.y());
        telemetry.addData("Bot Heading",Math.toDegrees(currentPose.heading()));
    }
    public void showLimeLightTelemetry() {
        telemetry.addLine("/// LIMELIGHT DATA ///");
        telemetry.addData("LL Tx:",turret.Tx);
        telemetry.addData("LL Ty:",turret.Ty);
        // Original filtered display: telemetry.addData("LL Ta:",turret.Ta);
        // Limelight reports target area as a percentage of the image.
        if (Double.isFinite(turret.rawTa)) telemetry.addData("LL TA", "%.4f%%", turret.rawTa);
        else telemetry.addData("LL TA", "NO TARGET");
    }
    public void runTestingCode() {
        telemetry.addLine("/// TESTING TELEMETRY ///");
        //highly variable, put whatever temporary testing you need here.

        double mult;
        if (gamepad1.dpad_up) { //finer control when holding up
            mult = 0.1;
        } else {
            mult = 1;
        }
        if (gamepad1.left_bumper) {
            if (gamepad1.dpad_left) { //left - right adjust turret pitch
                turretPitch += 0.001 * mult;
            }
            if (gamepad1.dpad_right) {
                turretPitch -= 0.001 * mult;
            }
        } else {
            if (gamepad1.dpad_left) { //left - right adjust turret yaw
                turretYaw -= 0.5;
            }
            if (gamepad1.dpad_right) {
                turretYaw += 0.5;
            }
            if (!(gamepad1.dpad_left || gamepad1.dpad_right)) {
                turretYaw = turret.autoYaw();
            }
        }
        turret.turretPitch(turretPitch);
        turretYaw = turret.checkTurretYaw(turretYaw);
        turret.setTurretYaw(turretYaw);

        telemetry.addData("intendedPitch", turretPitch);
        telemetry.addData("intendedYaw", turretYaw);
        telemetry.addData("yawPower", turret.pullServoPower(turretYaw));
        telemetry.addData("turretPos", turret.pullCurrentPosition());

        telemetry.addData("ShooterVelocity","%.1f",shooter.getVelocity());

        //PIDF adjustment code. Keep for potential future use. Activate sibling code when testing.

        telemetry.addData("kp:","%.5f",shooter.kp);
        telemetry.addData("ki:", "%.5f",shooter.ki);
        telemetry.addData("kd:", "%.5f",shooter.kd);
        telemetry.addData("kf:", "%.5f",shooter.kf);
        telemetry.addData("Target Velocity", "%.0f",shooter.TARGET_VELOCITY);
        telemetry.addData("Multiplier", shooter.multiplier);
        telemetry.addData("Target Variable:", shooter.AdjVar);

        if (gamepad1.y) {
            shooter.valueAdjustmentPos();
        }
        if (gamepad1.a) {
            shooter.valueAdjustmentNeg();
        }
        // Original: if (gamepad1.x) {
        // Advance once per press. Holding X across loops won't skip tuning variables.
        if (gamepad1.x && !previousTuningX) {
            shooter.targetAdjustment();
        }
        previousTuningX = gamepad1.x;
    }
}
