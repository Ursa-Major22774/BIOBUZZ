package org.firstinspires.ftc.teamcode.opModes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.utils.Timer;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

@Autonomous
public class BlueUp extends OpMode {
    private Follower follower;
    private Intake intake; //Initialize the intake
    private Transfer transfer; //Initialize the transfer

    private Timer pathTimer; //Creates a timer

    private PathState currentState = PathState.DRIVE_TO_GARDEN; //Declaring which state to start with will need to change to SHOOT state

    public enum PathState {
        //declaring each state for the state machine
        SHOOT,
        DRIVE_TO_GARDEN,
        DRIVE_TO_GARDEN_WAIT,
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
    private final Pose start = poseFactory.of(86.353, 133, 0);
    private final Pose path1 = poseFactory.of(134, 133, 0);
    private final Pose point2Start = poseFactory.of(134, 133, 0);
    private final Pose point2 = poseFactory.of(94.29, 118.28, 0);
    private final Pose point3 = poseFactory.of(130.63, 98.76, -28.2424);
    private final Pose point4 = poseFactory.of(94.26, 118.28, -28.2227);
    private final Pose point5 = poseFactory.of(131.05, 46.38, -62.902);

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
    }

    @Override
    public void start() {
        setState(PathState.DRIVE_TO_GARDEN); //Setting the starting state or case
    }

    private void setState(PathState newState) {
        currentState = newState;
        pathTimer.reset();
    }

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


}