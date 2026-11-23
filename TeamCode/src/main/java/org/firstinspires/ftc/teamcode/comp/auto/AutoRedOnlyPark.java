package org.firstinspires.ftc.teamcode.comp.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.configs.Configuration;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous(name = "Auto Red Only Park")
public class AutoRedOnlyPark extends OpMode {

    private Follower follower;
    private Configuration configuration;

    private final Pose start = new Pose(31, 133, Math.toRadians(0));
    private final Pose parkPose = new Pose(8, 120, Math.toRadians(0));

    private PathChain parkPath;

    private boolean pathStarted = false;

    public void buildPaths() {
        parkPath = follower.pathBuilder()
                .addPath(new BezierLine(start, parkPose))
                .setLinearHeadingInterpolation(
                        start.getHeading(),
                        parkPose.getHeading()
                )
                .build();
    }

    @Override
    public void init() {
        configuration = new Configuration(hardwareMap);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);

        configuration.intakeMotor.setPower(0);

        buildPaths();
    }

    @Override
    public void start() {
        follower.followPath(parkPath);
        pathStarted = true;
    }

    @Override
    public void loop() {
        follower.update();

        telemetry.addData("X: ", follower.getPose().getX());
        telemetry.addData("Y: ", follower.getPose().getY());
        telemetry.addData("Path Busy: ", follower.isBusy());
        telemetry.update();
    }
}