package org.firstinspires.ftc.teamcode.opModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
@Autonomous
public class RedAutoSelf extends OpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees(); //Sets the heading to degrees

    //Our pose
    private final Pose start = p.of(55.147, 8.5, 180);
    private final Pose path1 = p.of(7.5, 8.5, 180);
    private final Pose point2Start = p.of(7.5, 8.5, 180);
    private final Pose point2 = p.of(58.0101, 31.0516, 90);
    private final Pose point3Start = p.of(58.0101, 31.0516, 90);
    private final Pose point3 = p.of(46.59, 121.9772, 90);
    private final Pose point3Control1 = p.of(63.4665, 115.5077, 0);
    private final Pose point4 = p.of(46.59, 128.98, 90);
    private final Pose point5 = p.of(7.5, 117.2371, 90); //final pose of robot

    private Path park() {
        return line(startPose,park).linear(startPose, park);
    }


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose); // initalizing the startpose
    }

    @Override
    public void start() {

    }

    @Override
    public void loop() {

    }


}
