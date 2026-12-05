package org.firstinspires.ftc.teamcode.opModes;
import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
@Autonomous
public class RedPark extends OpMode {
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(14.0026, 132.7483, 270);
    private final Pose point1 = poseFactory.of(14.4172, 118.7458, 270);
    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }
    

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
    }
    @Override
    public void start() {
        // Start the path once when PLAY is pressed.
        follower.follow(path1());
    }
    @Override
    public void loop() {
        // Original: follower.follow(path1());
        // Update the existing path instead of restarting it every loop.
        follower.update();
        telemetry.addData("Park", follower.isBusy() ? "DRIVING" : "FINISHED");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.stop();
    }
}

