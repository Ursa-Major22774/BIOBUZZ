package org.firstinspires.ftc.teamcode.opModes;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.utils.Timer;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import org.firstinspires.ftc.teamcode.pedro.Constants;
@Autonomous
public class RedAutoSelf extends OpMode {
    private Follower follower;
    private Timer pathTimer; //Creates a timer

    private PathState currentState = PathState.DRIVE_TO_GARDEN; //Declaring which state to start with will need to change to SHOOT state

    public enum PathState {
        //declaring each state for the state machine
        SHOOT,
        DRIVE_TO_GARDEN,
        DRIVE_UNDER,
        INTAKE_FLOWER,
        DRIVE_T0_PARK,
        DONE

    }

    PathState pathState;

    //Creating all the poses
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(55.147, 8.5, 180);
    private final Pose path1 = poseFactory.of(7.5, 8.5, 180);
    private final Pose point2Start = poseFactory.of(7.5, 8.5, 180);
    private final Pose point2 = poseFactory.of(58.0101, 31.0516, 90);
    private final Pose point3Start = poseFactory.of(58.0101, 31.0516, 90);
    private final Pose point3 = poseFactory.of(46.59, 121.9772, 90);
    private final Pose point3Control1 = poseFactory.of(63.4665, 115.5077, 0);
    private final Pose point4 = poseFactory.of(46.59, 128.98, 90);
    private final Pose point5 = poseFactory.of(7.5, 117.2371, 90);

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
        return Paths.line(point3, point4).constant(point4); //There is no need for a .linear() because heading is constant
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start); //setting our starting pose
        pathTimer = new Timer(); //Create a new timer
    }

    @Override
    public void start(){
        setState(PathState.DRIVE_TO_GARDEN);
       // follower.follow(path1());
    }
    private void setState(PathState newState){
        currentState = newState;
        pathTimer.reset();
    }

    @Override
    public void loop() {
        follower.update();

        switch (currentState) {
            case DRIVE_TO_GARDEN:
                follower.follow(path1());
                if (!follower.isBusy()) {
                    setState(PathState.DRIVE_UNDER);
                }
                break;

            case DRIVE_UNDER:
                follower.follow(path2());
                if(!follower.isBusy()) {
                    setState(PathState.DONE);
                }
                break;

            case DONE:
                //This is the end state
                break;
        }

    }






}