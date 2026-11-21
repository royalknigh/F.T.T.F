package org.firstinspires.ftc.teamcode.comp.auto;

import static org.firstinspires.ftc.teamcode.configs.LaunchSystem.holdBall;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.configs.Configuration;
import org.firstinspires.ftc.teamcode.configs.LaunchSystem;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.comp.tele.TeleBioRed;
@Configurable
@Autonomous(name = "Auto Red Up ")
public class AutoRedUp extends OpMode {

    private Follower follower;
    private Timer pathTimer;
    private int pathState = 0;
//    private final Pose startPose = new Pose(89, 9, Math.toRadians(90));
//    private final Pose scorePose = new Pose(83, 21, Math.toRadians(70));
//    private final Pose lineup = new Pose(132, 35.5, Math.toRadians(0));
//    private final Pose pickupPose = new Pose(125, 35.5, Math.toRadians(0));
//    private final Pose bottomPose = new Pose(135, 9.5, Math.toRadians(0)); // x 135
//    private final Pose gatePickup = new Pose(135, 20, Math.toRadians(0));

    private final Pose start = new Pose(55, 9, Math.toRadians(180));
    private final Pose gradina = new Pose(9, 9, Math.toRadians(180));
    private final Pose lansareDown =  new Pose(47, 118, Math.toRadians(90));
    private final Pose flower1 = new Pose(47, 132, Math.toRadians(90));
    private final Pose flower2 = new Pose(10, 47, Math.toRadians(180));
    private final Pose lansareUp = new Pose(49, 25, Math.toRadians(90));
    private final Pose parcare1 = new Pose(11, 110, Math.toRadians(-167));
    private final Pose parcare2 = new Pose(10, 95, Math.toRadians(-175));
    //lansareUp
    //parcare2 pt final


    private Configuration configuration;
    private boolean hasStartedLaunch = false;
//    private boolean failsafe = false;
    private LaunchSystem launchSystem;
    private PathChain collectGradina, aruncareGradina, flower1Aruncare, collectFlower2,
            flower2Aruncare, preload, aruncarePreload, parcare
            ,scorePreload, alignRow, pickupRow, score, pickupBottom,
            score2, bottomLineup, score3, leave, scoreLineup;

    private ElapsedTime launchTimer = new ElapsedTime();

    public void buildPaths() {
        collectGradina = follower.pathBuilder()
                .addPath(new BezierLine(start, gradina))
                .addParametricCallback(0.5, () -> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(start.getHeading(), gradina.getHeading())
                .build();
        aruncareGradina = follower.pathBuilder()
                .addPath(new BezierCurve(gradina, new Pose(29, 111), lansareDown))
//                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0.1))
                .addParametricCallback(0.7, ()-> launchSystem.toggleTracking())
                .setLinearHeadingInterpolation(gradina.getHeading(), lansareDown.getHeading())
                .build();
        flower1Aruncare = follower.pathBuilder()
                .addPath(new BezierLine(lansareDown, flower1))
//                     .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(lansareDown.getHeading(), flower1.getHeading())
                .build();
        collectFlower2 = follower.pathBuilder()
                .addPath(new BezierCurve(flower1, new Pose(19,92), new Pose(43,43), flower2))
                // .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
                .addParametricCallback(0.8, ()-> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(flower1.getHeading(), flower2.getHeading())
                .build();
        flower2Aruncare = follower.pathBuilder()
                .addPath(new BezierLine(flower2, lansareUp)) //116, 41
                //.addParametricCallback(0.65, () -> follower.setMaxPower(0.75))
//                    .addTemporalCallback(2000, () -> {
//                        failsafe = true;
//                    })
                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(flower2.getHeading(), lansareUp.getHeading())
                .build();

        preload = follower.pathBuilder()
                .addPath(new BezierCurve(lansareUp, new Pose(13,40), new Pose(42,119), parcare1))
                .addParametricCallback(0.8, () -> configuration.intakeMotor.setPower(1))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(lansareUp.getHeading(), parcare1.getHeading())

                .addPath(new BezierLine(parcare1, parcare2))
                //.addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(parcare1.getHeading(), parcare2.getHeading())
                .build();
        aruncarePreload = follower.pathBuilder()
                .addPath(new BezierCurve(parcare2, new Pose(26,39), lansareUp))
//                    .addTemporalCallback(2000, () ->{
//                        failsafe = true;
//                    })
                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(parcare2.getHeading(), lansareUp.getHeading())
                .build();
        parcare = follower.pathBuilder()
                .addPath(new BezierCurve(lansareUp,new Pose(26,39), parcare2))
//                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(lansareUp.getHeading(), parcare2.getHeading())
                .build();
    }

    public void autonomousPathUpdate() {
        switch(pathState) {
            case 0:
                launchSystem.toggleTracking();
                launchSystem.start(TeleBioRed.speed);
                hasStartedLaunch = true;
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy() && launchTimer.seconds() > 1.5) {
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), TeleBioRed.speed)) {
                        follower.followPath(collectGradina);
                        launchSystem.toggleTracking();
                        setPathState(2);
                    }
                }
                break;
            case 2:
                if (!follower.isBusy()) {
                    follower.followPath(aruncareGradina);
                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    setPathState(3);
                }
                break;
            case 3:
                if (!follower.isBusy()) {

                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), TeleBioRed.speed)) {
                        follower.setMaxPower(1);
                        follower.followPath(flower1Aruncare);
                        hasStartedLaunch = false;
                        setPathState(4);
                    }
                }
                break;
            case 4:
                if (!follower.isBusy()) {

                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), TeleBioRed.speed)) {
                        follower.setMaxPower(1);
                        follower.followPath(collectFlower2);
                        hasStartedLaunch = false;
                        launchSystem.toggleTracking();
                        setPathState(5);
                    }
                }
                break;
            case 5:
                if (!follower.isBusy()) {
                    follower.followPath(flower2Aruncare);
                    launchSystem.toggleTracking();
                    setPathState(6);
                }
                break;
            case 6:
                if (!follower.isBusy()) {

                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), TeleBioRed.speed)) {
                        follower.setMaxPower(1);
                        follower.followPath(preload);
                        hasStartedLaunch = false;
                        launchSystem.toggleTracking();
                        setPathState(7);
                    }
                }
                break;
            case 7:
                if (!follower.isBusy()) {
                    follower.followPath(aruncarePreload);
                    launchSystem.toggleTracking();
                    setPathState(8);
                }
                break;
            case 8:
                if (!follower.isBusy()) {

                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), TeleBioRed.speed)) {
                        follower.setMaxPower(1);
                        follower.followPath(parcare);
                        hasStartedLaunch = false;
                        launchSystem.toggleTracking();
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

    @Override
    public void init() {
        pathTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        launchSystem = new LaunchSystem(new Configuration(hardwareMap), LaunchSystem.redHiveUp);
        configuration.stopper.setPosition(holdBall);
        buildPaths();
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
        setPathState(0);
    }

    @Override
    public void loop() {
        follower.update();
        launchSystem.updateTurret(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());

        double currentDist = launchSystem.returnDistance(follower.getPose());
//        TeleBioRed.speedCalculator(currentDist);
        configuration.marco.setPosition(TeleBioRed.angleCalculator(currentDist));
        autonomousPathUpdate();
        telemetry.addData("Path State", pathState);
        telemetry.addData("Distance: ", currentDist);
        telemetry.update();
    }

    @Override
    public void stop(){
        TeleBioRed.startPose = follower.getPose();
    }

//    public void
}