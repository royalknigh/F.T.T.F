
package org.firstinspires.ftc.teamcode.comp.auto.biobuzz;

import static org.firstinspires.ftc.teamcode.comp.auto.biobuzz.AutoRedUp1.speedAuto;
import static org.firstinspires.ftc.teamcode.comp.tele.TeleBioRed.rampUp;
import static org.firstinspires.ftc.teamcode.configs.Configuration.ramp2;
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

import org.firstinspires.ftc.teamcode.comp.tele.TeleBioRed;
import org.firstinspires.ftc.teamcode.configs.Configuration;
import org.firstinspires.ftc.teamcode.configs.LaunchSystem;
import org.firstinspires.ftc.teamcode.configs.LimelightController;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous(name = "Auto Red 🔴 Up - Full - No preload - DO NOT USE  ")
public class AutoRedUpFull extends OpMode {

    private Follower follower;
    private Timer pathTimer;
    private int pathState = 0;
    private Limelight3A limelight;
    private boolean blue=false;
    public boolean isDown=false;
    private boolean tilt=false;
    private boolean okay;
    private boolean checkShooting=false;
    private boolean cyberlis76=false;
    public double rampPos;
    public boolean endTracking=false;
    // Both horizontal and vertical mirroring applied

    private final Pose start = new Pose(55, 9, Math.toRadians(180));
    private final Pose gradina = new Pose(8.5, 9, Math.toRadians(180));
    private final Pose verificareTiltPose = new Pose(34, 17, Math.toRadians(180));
    private final Pose lansareDown = new Pose(47, 118, Math.toRadians(-150));
    private final Pose flower1 = new Pose(51.5, 131.43, Math.toRadians(100));
    private final Pose flower2 = new Pose(10, 47, Math.toRadians(180));
    private final Pose lansareUp = new Pose(55, 23, Math.toRadians(80));
    private final Pose parcare1 = new Pose(16, 118, Math.toRadians(-135));
    private final Pose parcare2 = new Pose(10, 99, Math.toRadians(0));
    private final Pose parcareParcare = new Pose(11, 99, Math.toRadians(0));
    private final Pose parcareCorectare = new Pose(19, 70, Math.toRadians(90));
    private final Pose verificareTiltPoseFlower = new Pose(44, 125, Math.toRadians(-60));


    private Configuration configuration;
    private boolean hasStartedLaunch = false;
    private LaunchSystem launchSystem;

    private PathChain collectGradina, verificareTiltGradina, aruncareGradinaUp, aruncareGradina,
            switchGoalDownUp, switchGoalUpDown, flower1Aruncare, preload, verificareTiltFlower,
            aruncarePreload, aruncarePreloadDown, collectFlower2, flower2Aruncare, flower2AruncareDown, parcareUp, parcareDown,
            parcareFloare, switchGoalDownFlower2;

    private ElapsedTime launchTimer = new ElapsedTime();
    private ElapsedTime launchTimer2 = new ElapsedTime();

    public void buildPaths() {

        collectGradina = follower.pathBuilder()
                .addPath(new BezierLine(start, gradina))
                .addParametricCallback(0.1, () -> isDown=false)
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(1, () -> launchTimer.reset())
                .setLinearHeadingInterpolation(start.getHeading(), gradina.getHeading())
                .build();

        aruncareGradina = follower.pathBuilder()
                .addPath(new BezierCurve(verificareTiltPose, new Pose(29, 111), lansareDown))
                .addParametricCallback(0.5, () -> configuration.intakeMotor.setPower(0.5))
                .addParametricCallback(0, () -> follower.setMaxPower(1))
                .addParametricCallback(0, () -> launchSystem.adjustOffset(4))
                .setLinearHeadingInterpolation(verificareTiltPose.getHeading(), lansareDown.getHeading())
                .build();

        verificareTiltGradina = follower.pathBuilder()
                .addPath(new BezierLine(gradina, verificareTiltPose))
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.2, () -> isDown=true)
                .setLinearHeadingInterpolation(gradina.getHeading(), verificareTiltPose.getHeading())
                .build();

        aruncareGradinaUp = follower.pathBuilder()
                .addPath(new BezierLine(verificareTiltPose, lansareUp))
                .addParametricCallback(0.5, () -> configuration.intakeMotor.setPower(0.5))
                .setLinearHeadingInterpolation(verificareTiltPose.getHeading(), lansareUp.getHeading())
                .build();

        switchGoalDownUp = follower.pathBuilder()
                .addPath(new BezierCurve(lansareDown, new Pose(7, 103), new Pose(16, 18), lansareUp))
                .addParametricCallback(0.2, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.9, () -> launchSystem.toggleTracking())
                .setLinearHeadingInterpolation(lansareDown.getHeading(), lansareUp.getHeading())
                .build();

        switchGoalDownFlower2 = follower.pathBuilder()
                .addPath(new BezierCurve(lansareDown, new Pose(2, 99.5), new Pose(61, 38), flower2))
//                .addParametricCallback(0.2, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.67, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.4, () -> isDown=true)
//                .addParametricCallback(0.7, () -> launchSystem.toggleTracking())
                .setLinearHeadingInterpolation(lansareDown.getHeading(), flower2.getHeading())
                .build();

        switchGoalUpDown = follower.pathBuilder()
                .addPath(new BezierCurve(lansareUp, new Pose(0.5, 31), new Pose(17, 110.3), lansareDown))
                .addParametricCallback(0.2, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.9, () -> launchSystem.toggleTracking())
                .setLinearHeadingInterpolation(lansareUp.getHeading(), lansareDown.getHeading())
                .build();

        flower1Aruncare = follower.pathBuilder()
                .addPath(new BezierCurve(lansareDown, new Pose(48, 93), flower1))//96, 51
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0, () -> launchSystem.adjustOffset(0))
                .addParametricCallback(0.5, () -> isDown=true)
                .addParametricCallback(0.85, () -> follower.setMaxPower(0.8))
                .addParametricCallback(1, () -> launchTimer.reset())
                .addParametricCallback(1, () -> launchTimer2.reset())
                .setLinearHeadingInterpolation(lansareDown.getHeading(), flower1.getHeading())
                .build();

        preload = follower.pathBuilder()
                .addPath(new BezierCurve(flower1, new Pose(45, 109), parcare1))
//                .addParametricCallback(0.3, () -> isDown=false)
                .addParametricCallback(0.8, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.5, () -> follower.setMaxPower(0.7))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(-150))

                .addPath(new BezierLine(parcare1, parcare2))
                .addParametricCallback(0, () -> follower.setMaxPower(0.75))
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(parcare1.getHeading(), parcare2.getHeading())
                .build();

        verificareTiltFlower = follower.pathBuilder()
                .addPath(new BezierLine(flower2, verificareTiltPoseFlower))
//                .addParametricCallback(0.9, () -> isDown=false)
                .setLinearHeadingInterpolation(flower2.getHeading(), verificareTiltPoseFlower.getHeading())
                .build();

        collectFlower2 = follower.pathBuilder()
                .addPath(new BezierLine(verificareTiltPoseFlower, flower2))
                .addParametricCallback(0.2, () -> isDown=true)
                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0, () -> follower.setMaxPower(1))
                .addParametricCallback(0.7, () -> follower.setMaxPower(0.8))
                .addParametricCallback(0.9, () -> launchTimer.reset())
                .setLinearHeadingInterpolation(verificareTiltPoseFlower.getHeading(), flower2.getHeading())
                .build();

        flower2Aruncare = follower.pathBuilder()
                .addPath(new BezierLine(flower2, lansareUp))
                .addParametricCallback(0.7, () -> configuration.intakeMotor.setPower(0.3))
                .addParametricCallback(0.5, () -> isDown=false)
                .setLinearHeadingInterpolation(flower2.getHeading(), lansareUp.getHeading())
                .build();
        flower2AruncareDown = follower.pathBuilder()
                .addPath(new BezierLine(flower2, lansareDown))
                .addParametricCallback(0.7, () -> configuration.intakeMotor.setPower(0.3))
                .addParametricCallback(0.5, () -> isDown=false)
                .setLinearHeadingInterpolation(flower2.getHeading(), lansareDown.getHeading())
                .build();

//        aruncarePreload = follower.pathBuilder()
//                .addPath(new BezierCurve(verificareTiltPoseFlower, new Pose(7, 103), new Pose(16, 18), lansareUp))
//                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(0))
//                .setLinearHeadingInterpolation(verificareTiltPoseFlower.getHeading(), lansareUp.getHeading())
//                .build();
//
//        aruncarePreloadDown = follower.pathBuilder()
//                .addPath(new BezierLine(verificareTiltPoseFlower, lansareDown))
//                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(0))
//                .setLinearHeadingInterpolation(verificareTiltPoseFlower.getHeading(), lansareDown.getHeading())
//                .build();

        parcareUp = follower.pathBuilder()
                .addPath(new BezierCurve(lansareUp, new Pose(26, 39), parcare2))
//                .addParametricCallback(0, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.5, () -> isDown=false)
                .addParametricCallback(0.4, () -> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(lansareUp.getHeading(), parcare2.getHeading())
                .build();
        parcareDown = follower.pathBuilder()
                .addPath(new BezierLine(lansareDown, parcare2))
//                .addParametricCallback(0, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.5, () -> isDown=false)
                .addParametricCallback(0.4, () -> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(lansareDown.getHeading(), parcare2.getHeading())
                .build();

        parcareFloare = follower.pathBuilder() //ignore this
                .addPath(new BezierLine(flower2, parcareCorectare))
                .addParametricCallback(0, () -> launchSystem.toggleTracking())
                .addParametricCallback(0.8, () -> isDown=false)
                .addParametricCallback(0, () -> configuration.intakeMotor.setPower(1))
                .addParametricCallback(0.767, () -> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(flower2.getHeading(), parcare2.getHeading())
                .addPath(new BezierLine(parcareCorectare, parcareParcare))
                .setConstantHeadingInterpolation(0)
                .build();
    }

    public void autonomousPathUpdate() {
        switch(pathState) {
            case 0:
                launchSystem.toggleTracking();
                launchSystem.start(TeleBioRed.speed);
                hasStartedLaunch = true;
                setPathState(1);
                launchTimer.reset();
                break;

            case 1:
                if (!follower.isBusy() && launchTimer.milliseconds() >= 105) {
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()),
                            speedCalculatorAuto(launchSystem.returnDistance(follower.getPose()))+10)) {
                        follower.setMaxPower(0.68);
                        follower.followPath(collectGradina);
                        setPathState(2);
                    }
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    if(!cyberlis76 && !follower.isBusy()){
                        launchTimer.reset();
                        cyberlis76=true;
                    }
                    if(launchTimer.milliseconds() >= 225) {
                        follower.followPath(verificareTiltGradina);
                        follower.setMaxPower(1);
                        cyberlis76=false;
                        hasStartedLaunch = false;
                        setPathState(3);
                    }
                }
                break;

            case 3:
                if (!follower.isBusy()) {
                    launchTimer.reset();
//                    launchSystem.toggleTracking();
                    while(!tilt && launchTimer.milliseconds() <= 300){
                        if(launchTimer.milliseconds() >= 150) {
                            tilt = LimelightController.checkTilt(limelight, blue, telemetry);
                            if (tilt) {
                                tilt = true;
                                break;
                            }
                        }
                    }
//                    launchSystem.toggleTracking();
                    if (tilt) {
                        follower.followPath(aruncareGradinaUp);
                        okay = false;
                    } else {
                        follower.followPath(aruncareGradina);
                        okay = true;
                    }

                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    launchSystem.idle();
                    setPathState(4);
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }

                    if(launchSystem.update(launchSystem.returnDistance(follower.getPose()),
                            speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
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
                    hasStartedLaunch = false;
                    tilt = false;
                    cyberlis76=false;
                    setPathState(5);
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    follower.setMaxPower(0);
                    if (!cyberlis76) {
                        launchTimer.reset();
                        launchTimer2.reset();
                        cyberlis76 = true;
                    }
                    configuration.launchMotor1.setVelocity(
                            speedCalculatorAuto(launchSystem.returnDistance(follower.getPose()))-10);

                    if (launchTimer.milliseconds() <= 2250) {
                        if (launchTimer2.milliseconds() >= 325) {
                            configuration.intakeMotor.setPower(0.66);
                            configuration.stopper.setPosition(launchSystem.passBall);
                            checkShooting = true;
                        }
                        configuration.launchMotor1.setVelocity(
                                speedCalculatorAuto(launchSystem.returnDistance(follower.getPose()))-10);
                    } else {
                        configuration.intakeMotor.setPower(0);
                        configuration.stopper.setPosition(launchSystem.holdBall);
                        launchSystem.start(TeleBioRed.speed);
                        checkShooting = false;
                        follower.setMaxPower(1);
                        follower.followPath(verificareTiltFlower); // ====
                        setPathState(7);
                    }
                }
                break;
            case 7: //check
                if (!follower.isBusy()) {
                    follower.setMaxPower(0);
                    launchTimer.reset();
//                    launchSystem.toggleTracking();

                    while(!tilt && launchTimer.milliseconds() <= 300){
                        if(launchTimer.milliseconds() >= 150) {
                            tilt = LimelightController.checkTilt(limelight, blue, telemetry);
                            if (tilt) {
                                tilt = true;
                                break;
                            }
                        }
                    }
//                    launchSystem.toggleTracking();
                    if (tilt) {
                        okay=false;
                    } else {
                        okay = true;
                    }
                    follower.followPath(collectFlower2);
                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    setPathState(8);
                }
                break;
//
//            case 8: //check
//                if (!follower.isBusy()) {
//                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
//                        launchSystem.start(TeleBioRed.speed);
//                        hasStartedLaunch = true;
//                    }
//                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()),
//                            speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
//                        follower.setMaxPower(1);
//                        hasStartedLaunch = false;
//                        if (okay) {
//                            follower.followPath(collectFlower2);
//                            launchTimer.reset();
//                            setPathState(9);
//                        } else {
//                            follower.followPath(switchGoalDownFlower2);
//                            launchTimer.reset();
//                            setPathState(91);
//                        }
//                    }
//                }
//                break;

//            case 91:
//                if (!follower.isBusy()) {
//                    follower.followPath(collectFlower2);
//                    hasStartedLaunch = false;
//                    setPathState(10);
//                }
//                break;

            case 8:
                if (!follower.isBusy()) {
                    if(launchTimer.milliseconds()<=650){
                        follower.setMaxPower(0);
                    }else {
                        follower.setMaxPower(1);
                        if(okay){
                            follower.followPath(flower2Aruncare);
                        }
                        else{
                            follower.followPath(flower2AruncareDown);
                        }
                        hasStartedLaunch = false;
                        setPathState(9);
                    }
                }
                break;
            case 9: //check
                if (!follower.isBusy()) {
                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()),
                            speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        follower.setMaxPower(1);
                        hasStartedLaunch = false;
                        if (okay) {
                            follower.followPath(parcareUp);
                            launchTimer.reset();
                            setPathState(10);
                        } else {
                            follower.followPath(parcareDown);
                            launchTimer.reset();
                            setPathState(10);
                        }
                    }
                }
                break;
            case 10:
                if (!follower.isBusy()) {
                    follower.setMaxPower(1);
                    endTracking=true;
                    hasStartedLaunch = false;
                    setPathState(-1);
                }
                break;
        }
    }

    public void ramp(boolean isDown){
        if(isDown && rampPos>=0.115){
            rampPos=rampPos-0.07;
            configuration.ramp1.setPosition(rampPos);
            ramp2.setPosition(rampPos);
        }
        else if(!isDown && rampPos <=0.625){
            rampPos=rampPos+0.07;
            configuration.ramp1.setPosition(rampPos);
            ramp2.setPosition(rampPos);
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
        launchSystem = new LaunchSystem(new Configuration(hardwareMap), LaunchSystem.redHiveUpAuto);
        configuration.stopper.setPosition(holdBall);
        configuration.ramp1.setPosition(rampUp);
        ramp2.setPosition(rampUp);
        isDown=false;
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
        rampPos = ramp2.getPosition();
        ramp(isDown);
        launchSystem.updateTurret(follower.getPose(),
                follower.getVelocity().getXComponent(),
                follower.getVelocity().getYComponent());

        double currentDist = launchSystem.returnDistance(follower.getPose());
        configuration.marco.setPosition(TeleBioRed.angleCalculator(currentDist));
        autonomousPathUpdate();
        if (!endTracking) {
            if (follower.getPose().getY() > 70)
                launchSystem.setGoalPose(LaunchSystem.redHiveDownAuto);
            else
                launchSystem.setGoalPose(LaunchSystem.redHiveUpAuto);
        }
        else{
            launchSystem.setGoalPose(new Pose(24, 99));
        }


        telemetry.addData("Okay: ", okay);
        telemetry.addData("lm1:", launchSystem.getVelocity1());
        telemetry.addData("speed: ", speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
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
}
