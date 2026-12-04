package org.firstinspires.ftc.teamcode.comp.auto.biobuzz;

import static org.firstinspires.ftc.teamcode.comp.auto.biobuzz.AutoRedUp1.speedAuto;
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
@Autonomous(name = "Auto Red Up 3 ")
public class AutoRedUp3 extends OpMode {

    private Follower follower;
    private Timer pathTimer;
    private int pathState = 0;
    private Limelight3A limelight;
    private boolean blue=false;
    private boolean tilt=false;
    private boolean okay;
    private boolean checkShooting=false;
    private boolean cyberlis76=false;

//    private final Pose startPose = new Pose(89, 9, Math.toRadians(90));
//    private final Pose scorePose = new Pose(83, 21, Math.toRadians(70));
//    private final Pose lineup = new Pose(132, 35.5, Math.toRadians(0));
//    private final Pose pickupPose = new Pose(125, 35.5, Math.toRadians(0));
//    private final Pose bottomPose = new Pose(135, 9.5, Math.toRadians(0)); // x 135
//    private final Pose gatePickup = new Pose(135, 20, Math.toRadians(0));

    private final Pose start = new Pose(55, 9, Math.toRadians(180));
    private final Pose gradina = new Pose(8.5, 9, Math.toRadians(180));
    private final Pose verificareTiltPose = new Pose(34, 17, Math.toRadians(180));
    private final Pose lansareDown =  new Pose(47, 118, Math.toRadians(110));
    private final Pose flower1 = new Pose(47, 130.5, Math.toRadians(90));
    private final Pose flower2 = new Pose(10, 47, Math.toRadians(180));
    private final Pose lansareUp = new Pose(55, 23, Math.toRadians(90));
    private final Pose parcare1 = new Pose(14, 118, Math.toRadians(-135));
    private final Pose parcare2 = new Pose(11, 91, Math.toRadians(-180));
    private final Pose verificareTiltPosePreload = new Pose(59, 125, Math.toRadians(-110));

    //lansareUp
    //parcare2 pt final


    //20 x

    //start (lanseaza) -> gradina (intake) ->
    // -> lansareDown(verifica tilt; if tilt trage; else !trage + se duce la lansareUp + lanseaza) ->
    // -> flower1 (colectare+lansare)->
    // -> parcare2 (colecteaza) ->
    // -> lansareUp (verifica tilt; if tilt trage; else !trage + se duce la lansareDown + lanseaza) ->
    // -> floare2 (colecteaza) ->
    // -> lansareDown(verifica tilt; if tilt trage; else !trage + se duce la lansareUp + lanseaza) ->
    // -> parcare



    private Configuration configuration;
    private boolean hasStartedLaunch = false;
    //    private boolean failsafe = false;
    private LaunchSystem launchSystem;

    private PathChain collectGradina, verificareTiltGradina, aruncareGradinaUp, aruncareGradina,
            switchGoalDownUp, switchGoalUpDown, flower1Aruncare,flower1AruncareB, preload, verificareTiltPreload, aruncarePreload,aruncarePreloadDown,
            collectFlower2,collectFlower21, flower2Aruncare, parcare, parcareFloare, switchGoalDownFlower2;

    private ElapsedTime launchTimer = new ElapsedTime();
    private ElapsedTime launchTimer2 = new ElapsedTime();

    public void buildPaths() {
        collectGradina = follower.pathBuilder()
                .addPath(new BezierLine(start, gradina))
                .addParametricCallback(0.1, () -> configuration.ramp1.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.1, () -> configuration.ramp2.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.3, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(1, ()-> launchTimer.reset())
                .setLinearHeadingInterpolation(start.getHeading(), gradina.getHeading())
                .build();
        aruncareGradina = follower.pathBuilder()
                .addPath(new BezierCurve(verificareTiltPose, new Pose(29, 111), lansareDown))
//                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0.4, () -> configuration.intakeMotor.setPower(0.1))
                .addParametricCallback(0, () -> follower.setMaxPower(1))
//                .addParametricCallback(0.7, ()-> launchSystem.toggleTracking())
                .setLinearHeadingInterpolation(verificareTiltPose.getHeading(), lansareDown.getHeading())
                .build();
        verificareTiltGradina = follower.pathBuilder()
                .addPath(new BezierLine(gradina, verificareTiltPose))
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.2, () -> configuration.ramp1.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(0.2, () -> configuration.ramp2.setPosition(TeleBioRed.rampDown))
                .setLinearHeadingInterpolation(gradina.getHeading(), verificareTiltPose.getHeading())
                .build();
        aruncareGradinaUp = follower.pathBuilder()
                .addPath(new BezierLine(verificareTiltPose, lansareUp))
                .setLinearHeadingInterpolation(verificareTiltPose.getHeading(), lansareUp.getHeading())
                .build();
        switchGoalDownUp = follower.pathBuilder()
                .addPath(new BezierCurve(lansareDown, new Pose(7, 103), new Pose(16, 18), lansareUp))
//                .addParametricCallback(0.1, () -> follower.setMaxPower(0.5))
                .addParametricCallback(0.2, () -> launchSystem.toggleTracking())
//                .addParametricCallback(0.7, () -> follower.setMaxPower(1))
                .addParametricCallback(0.9, () -> launchSystem.toggleTracking())
                .setLinearHeadingInterpolation(lansareDown.getHeading(), lansareUp.getHeading())
                .build();
        switchGoalDownFlower2 = follower.pathBuilder()
                .addPath(new BezierCurve(lansareDown, new Pose(2, 99.5), new Pose(61, 38), flower2))
//                .addParametricCallback(0.1, () -> follower.setMaxPower(0.5))
                .addParametricCallback(0.2, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.67, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.67, () -> configuration.ramp1.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(0.67, () -> configuration.ramp2.setPosition(TeleBioRed.rampDown))
                //.addParametricCallback(0.7, () -> follower.setMaxPower(1))
                .setLinearHeadingInterpolation(lansareDown.getHeading(), flower2.getHeading())
                .build();
        switchGoalUpDown = follower.pathBuilder()
                .addPath(new BezierCurve(lansareUp, new Pose(0.5, 31), new Pose(17, 110.3), lansareDown))
                .addParametricCallback(0.2, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.9, () -> launchSystem.toggleTracking())
                .setLinearHeadingInterpolation(lansareUp.getHeading(), lansareDown.getHeading())
                .build();
        flower1Aruncare = follower.pathBuilder()
                .addPath(new BezierCurve(lansareDown, new Pose(67.5, 96.96), flower1))
//                     .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.5, () -> configuration.ramp1.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(0.5, () -> configuration.ramp2.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(1, () -> launchTimer.reset())
                .addParametricCallback(1, () -> launchTimer2.reset())
                .setLinearHeadingInterpolation(lansareDown.getHeading(), flower1.getHeading())
                .build();
        flower1AruncareB = follower.pathBuilder()
                .addPath(new BezierLine(flower1, lansareDown))
//                     .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(flower1.getHeading(), lansareDown.getHeading())
                .build();
        preload = follower.pathBuilder()
                .addPath(new BezierCurve(flower1, new Pose(45, 102), parcare1))
                .addParametricCallback(0.1, () -> configuration.ramp1.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.1, () -> configuration.ramp2.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.8, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.5, () -> follower.setMaxPower(0.7))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setConstantHeadingInterpolation(180)

                .addPath(new BezierLine(parcare1, parcare2))
                //.addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0, () -> follower.setMaxPower(0.75))
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(parcare1.getHeading(), parcare2.getHeading())

                .build();
        verificareTiltPreload = follower.pathBuilder()
                .addPath(new BezierLine(parcare2, verificareTiltPosePreload))
                .setLinearHeadingInterpolation(parcare2.getHeading(), verificareTiltPosePreload.getHeading())
                .build();
        collectFlower2 = follower.pathBuilder()
                .addPath(new BezierLine(lansareUp, flower2))
                // .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
                .addParametricCallback(0, () -> configuration.ramp1.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(0, () -> configuration.ramp2.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(lansareUp.getHeading(), flower2.getHeading())
                .build();
        collectFlower21 = follower.pathBuilder()
                .addPath(new BezierLine(flower1, flower2))
                // .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
                .addParametricCallback(0, () -> configuration.ramp1.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(0, () -> configuration.ramp2.setPosition(TeleBioRed.rampDown))
                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(flower1.getHeading(), flower2.getHeading())
                .build();
        flower2Aruncare = follower.pathBuilder()
                .addPath(new BezierLine(flower2, lansareUp)) //116, 41
                //.addParametricCallback(0.65, () -> follower.setMaxPower(0.75))
//                    .addTemporalCallback(2000, () -> {
//                        failsafe = true;
//                    })
                .addParametricCallback(0.7, () -> configuration.intakeMotor.setPower(0))
                .addParametricCallback(0.5, () -> configuration.ramp1.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.5, () -> configuration.ramp2.setPosition(TeleBioRed.rampUp))
                .setLinearHeadingInterpolation(flower2.getHeading(), lansareUp.getHeading())
                .build();
        aruncarePreload = follower.pathBuilder()
                .addPath(new BezierCurve(verificareTiltPosePreload, new Pose(7, 103), new Pose(16, 18), lansareUp))
//                    .addTemporalCallback(2000, () ->{
//                        failsafe = true;
//                    })
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(verificareTiltPosePreload.getHeading(), lansareUp.getHeading())
                .build();
        aruncarePreloadDown = follower.pathBuilder()
                .addPath(new BezierLine(verificareTiltPosePreload, lansareDown))
//                    .addTemporalCallback(2000, () ->{
//                        failsafe = true;
//                    })
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(verificareTiltPosePreload.getHeading(), verificareTiltPosePreload.getHeading())
                .build();
        parcare = follower.pathBuilder()
                .addPath(new BezierCurve(lansareUp, new Pose(26, 39), parcare2))
                .addParametricCallback(0, () -> launchSystem.toggleTracking())
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .addParametricCallback(0.5, () -> configuration.ramp1.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.5, () -> configuration.ramp2.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.4, () -> configuration.intakeMotor.setPower(0))

                .setLinearHeadingInterpolation(lansareUp.getHeading(), parcare2.getHeading())
                .build();

        parcareFloare = follower.pathBuilder()
                .addPath(new BezierLine(flower2, parcare2))
                .addParametricCallback(0, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.7, () -> configuration.ramp1.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.7, () -> configuration.ramp2.setPosition(TeleBioRed.rampUp))
                .addParametricCallback(0.4, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(flower2.getHeading(), parcare2.getHeading())
                .build();
    }

    public void autonomousPathUpdate() {
        switch(pathState) {
            case 0:
                launchSystem.toggleTracking();
                launchSystem.start(TeleBioRed.speed);
                configuration.intakeMotor.setPower(1);
                hasStartedLaunch = true;
                setPathState(1);
                launchTimer.reset();
                break;
            case 1:
                if (!follower.isBusy() && launchTimer.milliseconds() >= 250) {
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())) + 25)) {
                        follower.setMaxPower(0.68);
                        follower.followPath(collectGradina);
//                        launchSystem.toggleTracking(); //on
                        setPathState(2);
                    }
                }
                break;
            case 2: //on
                if (!follower.isBusy()) {
                    if (!cyberlis76 && !follower.isBusy()) {
                        launchTimer.reset();
                        cyberlis76 = true;
                    }
                    if (launchTimer.milliseconds() >= 250) {
                        follower.followPath(verificareTiltGradina);
                        follower.setMaxPower(1);
                        cyberlis76 = false;
                        hasStartedLaunch = false;
                        setPathState(3);
                    }
                }
                break;
            case 3: //on
                if (!follower.isBusy()) {
                    launchTimer.reset();
                    while (!tilt && launchTimer.milliseconds() <= 500) {
                        tilt = LimelightController.checkTilt(limelight, blue, telemetry);
                        if (tilt) {
                            tilt = true;
                            break;
                        }
                    }
                    if (tilt) {
                        follower.followPath(aruncareGradinaUp);
                        okay = false;
                    } else {
                        follower.followPath(aruncareGradina);
                        okay = true;
                    }

                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    setPathState(4);
                }
                break;
            case 4:
                if (!follower.isBusy()) {

                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
//                        launchSystem.toggleTracking();//off
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        follower.setMaxPower(1);
                        hasStartedLaunch = false;
                        if (okay) {
                            follower.followPath(flower1Aruncare);
                            setPathState(5);
                        } else {
                            follower.followPath(switchGoalUpDown);
                            setPathState(41);
                        }
                    }
                }
                break;
            case 41:
                if (!follower.isBusy()) {
                    follower.followPath(flower1Aruncare);
                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    tilt = false;
//                    launchSystem.toggleTracking(); //on
                    setPathState(5);
                }
                break;
            case 5: //on
                if (!follower.isBusy()) {

                }

                break;
            case 6:
                if (!follower.isBusy()) {
                    follower.setMaxPower(1);
                    follower.followPath(verificareTiltPreload);
                    hasStartedLaunch = false;
                    setPathState(7);
                    tilt=false;
                }
                break;
            case 7:
                if (!follower.isBusy()) {
                    follower.setMaxPower(1);
                    launchTimer.reset();
                    while(!tilt && launchTimer.milliseconds() <= 500){
                        tilt = LimelightController.checkTilt(limelight, blue, telemetry);
                        if(tilt){
                            tilt=true;
                            break;
                        }
                    }
                    if (tilt) {
                        follower.followPath(collectFlower21);
                        okay=false;
                    } else {
                        follower.followPath(collectFlower2);
                        okay = true;
                    }
                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    setPathState(8);
                }
                break;
            case 8:
                if (!follower.isBusy()) {

                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        follower.setMaxPower(1);
                        hasStartedLaunch = false;
                        if (okay) {
                            follower.followPath(collectFlower2);
                            launchTimer.reset();
                            setPathState(10);
                        } else {
                            follower.followPath(switchGoalDownFlower2);
                            launchTimer.reset();
                            setPathState(10);
                        }
                    }
                }
                break;
            case 91:
                if (!follower.isBusy()) {
                    follower.followPath(collectFlower2);
                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    setPathState(10);
                }
                break;
            case 9:
                if (!follower.isBusy()) {
                    follower.followPath(flower2Aruncare);
                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    setPathState(10);
                }
                break;
            case 10:
                if (!follower.isBusy()) {
                        follower.setMaxPower(1);
                        hasStartedLaunch = false;
                        if(launchTimer.milliseconds() >= 225) {
                            follower.followPath(parcareFloare);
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
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(5);
        limelight.start();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        launchSystem = new LaunchSystem(new Configuration(hardwareMap), LaunchSystem.redHiveUp);
        configuration.stopper.setPosition(holdBall);
        configuration.ramp1.setPosition(TeleBioRed.rampUp);
        configuration.ramp2.setPosition(TeleBioRed.rampUp);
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
//        tilt = LimelightController.checkTilt(limelight, blue, telemetry);
        double currentDist = launchSystem.returnDistance(follower.getPose());
//        TeleBioRed.speedCalculator(currentDist);
        configuration.marco.setPosition(TeleBioRed.angleCalculator(currentDist));
        autonomousPathUpdate();
        if (follower.getPose().getY() > 70)
            launchSystem.setGoalPose(LaunchSystem.redHiveDown);
        else
            launchSystem.setGoalPose(LaunchSystem.redHiveUp);
        telemetry.addData("Okay: ", okay);
        telemetry.addData("Tilt: ", tilt);
        telemetry.addData("Timer: ", launchTimer.milliseconds());
        telemetry.addData("Timer2: ", launchTimer2.milliseconds());
        telemetry.addData("Shooting Flower: ", checkShooting);
        telemetry.addData("Path State", pathState);
        telemetry.addData("Path: ", follower.getCurrentPath());
        telemetry.addData("Distance: ", currentDist);
        telemetry.addData("Follower speed:", follower.getMaxPowerScaling());
        telemetry.update();
    }

    @Override
    public void stop(){
        TeleBioRed.startPose = follower.getPose();
    }
    public static double speedCalculatorAuto(double x) {
        speedAuto = 0.00536*x*x*x*x-0.967733*x*x*x+64.286*x*x-1853.90667*x+21397+35;
        LaunchSystem.idleVelocity = speedAuto;
        return speedAuto;
    }


//    public void
}