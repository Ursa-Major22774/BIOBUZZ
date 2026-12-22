package org.firstinspires.ftc.teamcode.opModes;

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
    private Follower follower;
    private Turret turret;

    double TurningMult = 1;
    double turretPitch = 0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap); //PedroPathing follower setup

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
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
        boolean flushingTriggered = (gamepad1.dpad_down);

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
        if (shooterTriggered) {
            //open gate here
            TurningMult = 0.333;
            shooter.shoot();
            transfer.transfer();
            intake.intake();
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

        //testing code; remove when no longer relevant
        double mult;
        if (gamepad1.dpad_up) {
            mult = 0.1;
        } else {
            mult = 1;
        }
        if (gamepad1.dpad_left) {
            turretPitch += 0.001*mult;
        }
        if (gamepad1.dpad_right) {
            turretPitch -= 0.001*mult;
        }
        turret.turretPitch(turretPitch);
        telemetry.addData("intendedPitch", turretPitch);

        telemetry.addData("TrueDist", turret.trueDistance);

        telemetry.addData("ShooterVelocity", shooter.getVelocity());

        //PIDF adjustment code. Keep for potential future use. Activate sibling code when testing.

        telemetry.addData("kp:", shooter.kp);
        telemetry.addData("ki:", shooter.ki);
        telemetry.addData("kd:", shooter.kd);
        telemetry.addData("kf:", shooter.kf);
        telemetry.addData("Target Velocity", shooter.TARGET_VELOCITY);
        telemetry.addData("Target Variable:", shooter.AdjVar);

        if (gamepad1.y) {
            shooter.valueAdjustmentPos();
        }
        if (gamepad1.a) {
            shooter.valueAdjustmentNeg();
        }
        if (gamepad1.x) {
            shooter.targetAdjustment();
        }
        telemetry.update();
    }
}
