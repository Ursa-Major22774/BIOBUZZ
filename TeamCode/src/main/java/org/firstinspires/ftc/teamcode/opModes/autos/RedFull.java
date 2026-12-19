package org.firstinspires.ftc.teamcode.opModes.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

@Autonomous
public class RedFull extends OpMode {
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
        DRIVE_ALMOST_UNDER,
        DRIVE_ALMOST_UNDER_WAIT,
        DRIVE_UNDER,
        DRIVE_UNDER_WAIT,
        FLOWER,
        FLOWER_WAIT,
        INTAKE_FLOWER,
        DRIVE_T0_PARK,
        DRIVE_TO_PARK_WAIT,
        DONE

    }

    PathState pathState;

    //Creating all the poses
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(55.147, 8.5, 180);
    private final Pose path1 = poseFactory.of(8.5, 8.5, 180);
    private final Pose point2Start = poseFactory.of(8.5, 86.5, 90);
    private final Pose point2 = poseFactory.of(70, 31.0516, 90);
    private final Pose point3Start = poseFactory.of(70, 31.0516, 90);
    private final Pose point3 = poseFactory.of(60, 110, 90);
    private final Pose point3Control1 = poseFactory.of(73.4665, 135, 0);
    private final Pose point4 = poseFactory.of(60, 125, 90);
    private final Pose point5 = poseFactory.of(12, 117.2371, 90);


    //Creating all the paths
    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).linear(point3Start, point4); //There is no need for a .linear() because heading is constant
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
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
                    setState(PathState.DRIVE_ALMOST_UNDER);
                }
                break;

            case DRIVE_ALMOST_UNDER:
                intake.stop();
                transfer.stop();
                follower.follow(path2());
                setState(PathState.DRIVE_ALMOST_UNDER_WAIT);
                break;

            case DRIVE_ALMOST_UNDER_WAIT:
                if (!follower.isBusy()) {
                    setState(PathState.DRIVE_UNDER);
                }
                break;

            case DRIVE_UNDER:
                follower.follow(path3());
                setState(PathState.DRIVE_UNDER_WAIT);
                break;

            case DRIVE_UNDER_WAIT:
                if (!follower.isBusy()) {
                    setState(PathState.FLOWER);
                }
                break;

            case FLOWER:
                follower.follow(path4());
                setState(PathState.FLOWER_WAIT);
                intake.intake();
                transfer.transfer();
                break;

            case FLOWER_WAIT:
                if (!follower.isBusy() && pathTimer.seconds() >= 2) {
                    intake.stop();
                    transfer.stop();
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
            case DONE:
                //This is the end state
                follower.hold(point5);
                break;
        }

    }


}