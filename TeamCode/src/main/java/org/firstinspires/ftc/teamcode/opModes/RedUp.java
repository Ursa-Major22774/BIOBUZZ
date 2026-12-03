package org.firstinspires.ftc.teamcode.opModes;
import static org.firstinspires.ftc.teamcode.opModes.RedUp.PathState.DRIVE_TO_FLOWER;
import static org.firstinspires.ftc.teamcode.opModes.RedUp.PathState.DRIVE_TO_FLOWER_WAIT;
import static org.firstinspires.ftc.teamcode.opModes.RedUp.PathState.DRIVE_TO_SHOOTING;
import static org.firstinspires.ftc.teamcode.opModes.RedUp.PathState.DRIVE_TO_SHOOTING_POINT_2;
import static org.firstinspires.ftc.teamcode.opModes.RedUp.PathState.DRIVE_TO_SHOOTING_WAIT;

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
public class RedUp extends OpMode {
    private Follower follower;
    private Intake intake; //Initialize the intake
    private Transfer transfer; //Initialize the transfer
    private Timer pathTimer; //Creates a timer

    private RedFull.PathState currentState = RedFull.PathState.DRIVE_TO_GARDEN; //Declaring which state to start with will need to change to SHOOT state

    public enum PathState {
        //declaring each state for the state machine
        SHOOT,
        DRIVE_TO_GARDEN,
        DRIVE_TO_GARDEN_WAIT,
        DRIVE_TO_SHOOTING,
        DRIVE_TO_SHOOTING_WAIT,
        DRIVE_TO_FLOWER,
        DRIVE_TO_FLOWER_WAIT,
        DRIVE_TO_SHOOTING_POINT_2,
        DRIVE_TO_SHOOTING_POINT_2_WAIT,
        INTAKE_FLOWER,
        DRIVE_T0_PARK,
        DRIVE_TO_PARK_WAIT,
        DONE

    }

    RedFull.PathState pathState;

    //Creating all the poses
    private final Pose start = poseFactory.of(55.147, 8.5, 180);
    private final Pose path1 = poseFactory.of(7.5, 8.5, 180);
    private final Pose point2Start = poseFactory.of(7.5, 8.5, 180);
    private final Pose point2 = poseFactory.of(47.2419, 23.2207, 180);
    private final Pose point3 = poseFactory.of(10.8691, 42.7388, 151.7815);
    private final Pose point4 = poseFactory.of(47.24, 23.22, 151.7794);
    private final Pose point5 = poseFactory.of(10.4548, 95.1201, 117.095);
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
    }

    @Override
    public void start() {
        setState(RedFull.PathState.DRIVE_TO_GARDEN); //Setting the starting state or case
    }

    private void setState(RedFull.PathState newState) {
        currentState = newState;
        pathTimer.reset();
    }

    @Override
    public void loop() {
        pathTimer.seconds(); //Setting path timer in seconds
        telemetry.addData("Auto timer", pathTimer.get());
        telemetry.addData("Current State", currentState);
        follower.update();

        switch (currentState) {
            case DRIVE_TO_GARDEN:
                intake.intake(); //Turning on the intake
                transfer.transfer(); //Turning on the transfer
                follower.follow(path1()); //follow path 1
                intake.stop(); //Stop the intake
                transfer.stop(); //Stop the transfer
                setState(RedFull.PathState.DRIVE_TO_GARDEN_WAIT);
                break;
            case DRIVE_TO_GARDEN_WAIT:
                if (!follower.isBusy()) { //Case is checking that that the follower is not busy and moves to next moving state. Make sure the IF statement is in a separate case
                    setState(RedFull.PathState.DRIVE_);
                }
                break;

            case DRIVE_TO_SHOOTING:
                follower.follow(path2());
                setState(RedFull.PathState.DRIVE_ALMOST_UNDER_WAIT);
                break;

            case DRIVE_TO_SHOOTING_WAIT:
                if (!follower.isBusy()) {
                    setState(RedFull.PathState.DRIVE_UNDER);
                }
                break;

            case DRIVE_TO_FLOWER:
                follower.follow(path3());
                setState(RedFull.PathState.DRIVE_UNDER_WAIT);
                break;

            case DRIVE_TO_FLOWER_WAIT:
                if (!follower.isBusy()) {
                    setState(RedFull.PathState.FLOWER);
                }
                break;

            case DRIVE_TO_SHOOTING_POINT_2:
                follower.follow(path4());
                setState(RedFull.PathState.FLOWER_WAIT);
                break;

            case DRIVE_TO_SHOOTING_POINT_2_WAIT:                    :
                if (!follower.isBusy()) {
                    setState(RedFull.PathState.DRIVE_T0_PARK);
                }
                break;

            case DRIVE_T0_PARK:
                follower.follow(path5());
                setState(RedFull.PathState.DRIVE_TO_PARK_WAIT);
                break;

            case DRIVE_TO_PARK_WAIT:
                if (!follower.isBusy()) {
                    setState(RedFull.PathState.DONE);
                }
            case DONE:
                //This is the end state
                break;
        }

    }

}
