package org.firstinspires.ftc.teamcode.comp.auto.biobuzz;

import static org.firstinspires.ftc.teamcode.configs.LaunchSystem.holdBall;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.configs.Configuration;
import org.firstinspires.ftc.teamcode.configs.LaunchSystem;
import org.firstinspires.ftc.teamcode.configs.LimelightController;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.comp.tele.TeleBioRed;

@Configurable
@Autonomous(name = "Auto Blue 🔵 Down Launch & Park")
public class AutoBlueDownLaunchPark extends OpMode {

    private Limelight3A limelight;
    private Follower follower;
    private Timer pathTimer;

    private int pathState = 0;
    static double speedAuto;
    private boolean cyberlis76 = false;
    private boolean blue = true;
    private boolean tilt = false;
    private boolean endTracking = false;
    private double angle = 0;

    private final Pose start = new Pose(79, 8, Math.toRadians(0));
    private final Pose parkPose = new Pose(136, 24, Math.toRadians(180));

    private Configuration configuration;
    private boolean hasStartedLaunch = false;

    private LaunchSystem launchSystem;

    private PathChain parkPath;

    private ElapsedTime launchTimer = new ElapsedTime();
    private ElapsedTime launchTimer1 = new ElapsedTime();

    public void buildPaths() {

        parkPath = follower.pathBuilder()
                .addPath(new BezierCurve(start, new Pose(93, 48), parkPose))
                .setLinearHeadingInterpolation(start.getHeading(), parkPose.getHeading())
                .build();

    }

    @Override
    public void init() {

        pathTimer = new Timer();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(7);
        limelight.start();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);

        // Initialize configuration BEFORE using it
        configuration = new Configuration(hardwareMap);

        launchSystem = new LaunchSystem(
                configuration,
                LaunchSystem.redHiveUpAuto
        );

        configuration.marco.setPosition(TeleBioRed.rampUp);
        configuration.stopper.setPosition(holdBall);
        configuration.ramp1.setPosition(TeleBioRed.rampUp);
        configuration.ramp2.setPosition(TeleBioRed.rampUp);
        buildPaths();
    }

    @Override
    public void init_loop() {

        follower.update();

        double currentDist =
                launchSystem.returnDistance(follower.getPose());

        telemetry.addData("x: ", follower.getPose().getX());
        telemetry.addData("y: ", follower.getPose().getY());
        telemetry.addData("Distance: ", currentDist);
        telemetry.addData("Tilt: ", tilt);

        telemetry.update();
    }

    @Override
    public void loop() {

        follower.update();
        //..............................................................................................................................
        // Update Limelight tilt

        launchSystem.updateTurret(
                follower.getPose(),
                follower.getVelocity().getXComponent(),
                follower.getVelocity().getYComponent()
        );

        double currentDist =
                launchSystem.returnDistance(follower.getPose());

        angle = TeleBioRed.angleCalculator(currentDist);

        configuration.marco.setPosition(angle);

        // Switch between upper and lower hive
        if (follower.getPose().getY() > 70 && !endTracking) {
            launchSystem.setGoalPose(LaunchSystem.blueHiveUp);
        } else {
            launchSystem.setGoalPose(LaunchSystem.blueHiveDown);
        }

        if (endTracking) {
            launchSystem.setGoalPose(new Pose(125, 24));
        }

        autonomousPathUpdate();

        telemetry.addData("x: ", follower.getPose().getX());
        telemetry.addData("y: ", follower.getPose().getY());
        telemetry.addData("Angle:", angle);

        telemetry.addData("Velocity", "%.0f / %.0f",
                launchSystem.getVelocity(),
                speedCalculatorAuto(currentDist));

        telemetry.addData("Launch Timer: ", launchTimer.seconds());
        telemetry.addData("Path State", pathState);
        telemetry.addData("Distance: ", currentDist);
        telemetry.addData("Tilt: ", tilt);

        telemetry.update();
    }

    public void autonomousPathUpdate() {

        switch (pathState) {

            case 0:
                launchSystem.toggleTracking();//on
                launchSystem.start(speedAuto);
                launchTimer.reset();
                hasStartedLaunch = true;
                launchSystem.adjustOffset(8);
                setPathState(1);
                break;

            case 1:
                if (!follower.isBusy() && launchTimer1.seconds() < 27) {
                    follower.update();
                    tilt = LimelightController.checkTilt(limelight, blue, telemetry);

                    if (tilt) {
                        if (launchSystem.update(
                                launchSystem.returnDistance(follower.getPose()),
                                speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())) + 25
                        )) {

                            follower.setMaxPower(1);
                            follower.followPath(parkPath);
                            launchSystem.adjustOffset(-8);
                            endTracking = true;
                            launchSystem.setGoalPose(new Pose(128, 24));
                            launchTimer.reset();
                            setPathState(-1);
                        }
                    }

                    else if (launchTimer1.seconds() >= 27) {
                        follower.setMaxPower(1);
                        launchSystem.adjustOffset(-8);
                        endTracking = true;

                        launchSystem.setGoalPose(new Pose(128, 24));
                        follower.followPath(parkPath);
                        setPathState(-1);

                    }

                }
                break;

        }
    }

    public void setPathState(int state) {
        pathState = state;
        pathTimer.resetTimer();
    }

    public static double speedCalculatorAuto(double x) {

        speedAuto = 0.00536 * x * x * x * x
                - 0.967733 * x * x * x
                + 64.286 * x * x
                - 1853.90667 * x
                + 21397;

        LaunchSystem.idleVelocity = speedAuto;

        return speedAuto;
    }

    @Override
    public void start() {
        setPathState(0);
    }

    public static void speedCalculator(double x) {

        speedAuto = 0.00536 * x * x * x * x
                - 0.967733 * x * x * x
                + 64.286 * x * x
                - 1853.90667 * x
                + 21397 + 35;

        LaunchSystem.idleVelocity = speedAuto;
    }

    @Override
    public void stop() {
        if (follower != null) {
            TeleBioRed.startPose = follower.getPose();
        }

        if (limelight != null) {
            limelight.stop();
        }
    }
}