package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "FirstAuton", group = "Autonomous")
public class FirstAuton extends OpMode {

    public double deg(double deg) {
        return Math.toRadians(deg);
    }

    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private int pathState = 0; // no path is loaded

    private Pose startPose = new Pose(0, 0, deg(90)); // pos0
    private Pose pos1 = new Pose(10, 10, deg(180));
    private Pose pos2 = new Pose(20, -20, deg(1));
    private PathChain path1;
    private Path path2;

    public void buildPaths() {
        path1 = follower.pathBuilder()
                .addPath(new BezierCurve(startPose, pos1))
                .build();

        path2 = new Path(
                new BezierCurve(
                        pos1,
                        pos2
                )
        );
    }

    public void autonPathUpdate() {
        switch (pathState) {
            case 0:
                follower.followPath(path1);
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy()) {
                    follower.followPath(path2);
                    setPathState(-1); // use 2 if we had a third path
                }
        }
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);

    }

    /** This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system **/
    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    @Override
    public void loop() {
        follower.update();

        autonPathUpdate();

        telemetry.addData("Path State", pathState);
    }
}
