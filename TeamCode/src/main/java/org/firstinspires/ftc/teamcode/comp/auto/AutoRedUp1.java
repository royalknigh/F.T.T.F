
package org.firstinspires.ftc.teamcode.comp.auto;

import static org.firstinspires.ftc.teamcode.configs.LaunchSystem.holdBall;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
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
@Autonomous(name = "Auto Red Up - Gradina + Floare1")
public class AutoRedUp1 extends OpMode {

    private Limelight3A limelight;
    private Follower follower;
    private Timer pathTimer;

    private int pathState = 0;
    static double speedAuto;

    private boolean blue = false;
    private boolean tilt;
    private double angle = 0;

    private final Pose start = new Pose(56, 8, Math.toRadians(180));
    private final Pose garden = new Pose(10, 8, Math.toRadians(180));
    private final Pose launchUp = new Pose(55, 14 , Math.toRadians(90));
    private final Pose flower1 = new Pose(10, 47, Math.toRadians(180));
    private final Pose parking1 = new Pose(8, 98, Math.toRadians(-90));

    private Configuration configuration;
    private boolean hasStartedLaunch = false;

    private LaunchSystem launchSystem;

    private PathChain collectGarden, launchGarden,
            flowerA, launchflowerA, parking;

    private ElapsedTime launchTimer = new ElapsedTime();
    private ElapsedTime launchTimer1= new ElapsedTime();

    public void buildPaths() {

        collectGarden = follower.pathBuilder()
                .addPath(new BezierLine(start, garden))
                .addParametricCallback(0.1, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.1, ()-> configuration.ramp1.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.1, ()-> configuration.ramp2.setPosition(TeleBioRed.rampUp))
                .setLinearHeadingInterpolation(start.getHeading(), garden.getHeading())
                .build();

        launchGarden = follower.pathBuilder()
                .addPath(new BezierLine(garden, launchUp))
                .addParametricCallback(0.4, () -> configuration.intakeMotor.setPower(0.1))
                .setLinearHeadingInterpolation(garden.getHeading(), launchUp.getHeading())
                .build();

        flowerA = follower.pathBuilder()
                .addPath(new BezierCurve(launchUp,
                        new Pose(31, 30),
                        new Pose(46, 52), flower1))
                .addParametricCallback(0.2, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0, ()-> configuration.ramp1.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(0, ()-> configuration.ramp2.setPosition(TeleBioRed.rampDown))
                .setLinearHeadingInterpolation(
                        launchUp.getHeading(), flower1.getHeading())
                .build();

        launchflowerA = follower.pathBuilder()
                .addPath(new BezierLine(flower1, launchUp))
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(0.1))
                .addParametricCallback(0.4, ()-> configuration.ramp1.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.4, ()-> configuration.ramp2.setPosition(TeleBioRed.rampUp))
                .setLinearHeadingInterpolation(flower1.getHeading(), launchUp.getHeading())
                .build();

        parking = follower.pathBuilder()
                .addPath(new BezierCurve(launchUp,
                        new Pose(21, 44), parking1))
                .setLinearHeadingInterpolation(launchUp.getHeading(), parking1.getHeading())
                .build();
    }

    @Override
    public void init() {

        pathTimer = new Timer();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(5);
        limelight.start();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);

        // Initialize configuration BEFORE using it
        configuration = new Configuration(hardwareMap);

        launchSystem = new LaunchSystem(
                configuration,
                LaunchSystem.redHiveUp
        );

        configuration.marco.setPosition(TeleBioRed.rampUp);
        configuration.stopper.setPosition(holdBall);
        configuration.ramp1.setPosition(TeleBioRed.rampUp);
        configuration.ramp2.setPosition(TeleBioRed.rampUp);
        buildPaths();
    }

    @Override
    public void init_loop() {

        tilt = LimelightController.checkTilt(
                limelight, blue, telemetry);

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
        tilt = LimelightController.checkTilt(
                limelight, blue, telemetry);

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
        if (follower.getPose().getY() > 70) {
            launchSystem.setGoalPose(LaunchSystem.redHiveDown);
        } else {
            launchSystem.setGoalPose(LaunchSystem.redHiveUp);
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
                launchTimer1.reset();
                launchSystem.toggleTracking();//on
                launchSystem.start(speedAuto);
                launchTimer.reset();
                hasStartedLaunch = true;
                setPathState(1);
                break;

            case 1:
                if (!follower.isBusy() && launchTimer1.seconds()<27) {

                    follower.update();

                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {

                        follower.setMaxPower(0.7);
                        follower.followPath(collectGarden);
                        launchSystem.toggleTracking();//off
                        launchTimer.reset();
                        setPathState(2);
                    }
                }
                break;

            case 2:
                if (!follower.isBusy() && launchTimer.seconds()>3 && launchTimer1.seconds()<27) {

                    hasStartedLaunch = false;

                    follower.followPath(launchGarden);
                    launchSystem.toggleTracking();//on
                    follower.setMaxPower(1);
                    launchTimer.reset();
                    setPathState(3);
                }
                else if(launchTimer1.seconds()>=27){
                    follower.setMaxPower(1);
                    follower.followPath(parking);
                    setPathState(-1);

                }

                break;

            case 3:
                if (!follower.isBusy() && launchTimer.seconds()<25) {
                    tilt = LimelightController.checkTilt(limelight, blue, telemetry);
                    if (tilt) {

                        if (!launchSystem.isLaunching() && !hasStartedLaunch) {

                            launchSystem.start(
                                    speedCalculatorAuto(
                                            launchSystem.returnDistance(follower.getPose())
                                    )
                            );

                            hasStartedLaunch = true;
                        }

                        if (launchSystem.update(
                                launchSystem.returnDistance(follower.getPose()),
                                speedCalculatorAuto(
                                        launchSystem.returnDistance(follower.getPose())
                                ))) {

                            follower.setMaxPower(1);
                            follower.followPath(flowerA);

                            hasStartedLaunch = false;

                            setPathState(4);

                            launchSystem.toggleTracking();//off
                            launchTimer.reset();
                        }
                    } else if (launchTimer1.seconds() >= 27) {
                        follower.followPath(parking);
                    }

//                }else if(launchTimer1.seconds()>=27){
//                    follower.followPath(follower.pathBuilder()
//                            .addPath(new BezierLine(new Pose(follower.getPose().getX(), follower.getPose().getY()), parking1))
//                            .addParametricCallback(0.1, ()-> configuration.ramp1.setPosition(TeleBioRed.rampUp))
//                            .addParametricCallback(0.1, ()-> configuration.ramp2.setPosition(TeleBioRed.rampUp))
//                            .setLinearHeadingInterpolation(follower.getHeading(), parking1.getHeading())
//                            .build());
                }
                break;

            case 4:
                if (!follower.isBusy() && launchTimer.seconds() > 3 && launchTimer1.seconds()<27) {

                    follower.followPath(launchflowerA);
                    follower.setMaxPower(1);
                    launchTimer.reset();
                    launchSystem.toggleTracking();//on
                    setPathState(5);
                }
                else if(launchTimer1.seconds()>=27){
                    follower.setMaxPower(1);
                    follower.followPath(parking);
                    setPathState(-1);
                }
                break;

            case 5:
                if (!follower.isBusy() /*&& launchTimer.seconds()>2*/) {
                    launchSystem.toggleTracking();
                    while(!tilt && launchTimer.milliseconds() <= 500){
                        tilt = LimelightController.checkTilt(limelight, blue, telemetry);
                        if(tilt){
                            tilt=true;
                            break;
                        }
                    }
                    launchSystem.toggleTracking();

                    if (tilt) {

                        if (!launchSystem.isLaunching()
                                && !hasStartedLaunch) {

                            launchSystem.start(
                                    speedCalculatorAuto(
                                            launchSystem.returnDistance(follower.getPose())
                                    )
                            );

                            hasStartedLaunch = true;
                        }

                        if (launchSystem.update(
                                launchSystem.returnDistance(follower.getPose()),
                                speedCalculatorAuto(
                                        launchSystem.returnDistance(follower.getPose())
                                ))) {

                            follower.setMaxPower(1);
                            follower.followPath(parking);

                            hasStartedLaunch = false;

                            launchSystem.toggleTracking();//off

                            setPathState(6);
                            launchTimer.reset();
                        }
                    } else if(launchTimer1.seconds()>=27){
                        follower.followPath(parking);
                    }
                }
                break;

            case 6:
                if (!follower.isBusy()) {

                    launchSystem.setGoalPose(new Pose(49, 24));

                    if (launchTimer.milliseconds() > 800) {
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

        speedAuto = 0.0656205 * (x * x)
                + 0.27891 * x
                + 1773.22671 + 35;

        LaunchSystem.idleVelocity = speedAuto;

        return speedAuto;
    }

    @Override
    public void start() {
        setPathState(0);
    }

    public static void speedCalculator(double x) {

        speedAuto = 0.0656205 * (x * x)
                + 0.27891 * x
                + 1773.22671 + 15;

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
