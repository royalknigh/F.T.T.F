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
@Autonomous(name = "Auto Red Up - Gradina + Floare1 ")
public class AutoRedTest extends OpMode {
    private Limelight3A limelight;

    private Follower follower;
    private Timer pathTimer;
    private int pathState = 0;
    static double speedAuto;
    private boolean blue=false;
    private boolean tilt;
//    private final Pose startPose = new Pose(9, 9, Math.toRadians(180));
//    private final Pose scorePose = new Pose(83, 21, Math.toRadians(70));
//    private final Pose lineup = new Pose(132, 35.5, Math.toRadians(0));
//    private final Pose pickupPose = new Pose(125, 35.5, Math.toRadians(0));
//    private final Pose bottomPose = new Pose(135, 9.5, Math.toRadians(0)); // x 135
//    private final Pose gatePickup = new Pose(135, 20, Math.toRadians(0));
    private double angle=0;
    private final Pose start = new Pose(55, 9, Math.toRadians(180));
    private final Pose gradina = new Pose(7, 6, Math.toRadians(180));
    private final Pose lansareDown =  new Pose(47, 125, Math.toRadians(180));
    //private final Pose flower1 = new Pose(47, 132, Math.toRadians(90));
    //private final Pose flower2 = new Pose(10, 47, Math.toRadians(180));
   // private final Pose lansareUp = new Pose(49, 25, Math.toRadians(90));

//    private final Pose parcare1 = new Pose(11, 97, Math.toRadians(-100)); // preload
    //lansareDown
    private final Pose floare1 = new Pose(10,47, Math.toRadians(180));
    private final Pose parcare2 = new Pose(8, 93, Math.toRadians(-90));



    private Configuration configuration;
    private boolean hasStartedLaunch = false;
    //    private boolean failsafe = false;
    private LaunchSystem launchSystem;
    private PathChain collectGradina, aruncareGradina,
            aruncareFloareA, floareA, parcare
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
                .setLinearHeadingInterpolation(gradina.getHeading(), lansareDown.getHeading())
                .build();


        floareA = follower.pathBuilder()
                .addPath(new BezierCurve(lansareDown, new Pose(5, 35.5), new Pose(63, 44), floare1))
                .addParametricCallback(0.7, () -> configuration.intakeMotor.setPower(1))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(lansareDown.getHeading(), floare1.getHeading())
                .build();
        aruncareFloareA = follower.pathBuilder()
                .addPath(new BezierLine(floare1, lansareDown))
//                    .addTemporalCallback(2000, () ->{
//                        failsafe = true;
//                    })
                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
                .setLinearHeadingInterpolation(floare1.getHeading(), lansareDown.getHeading())
                .build();

        parcare = follower.pathBuilder()
                .addPath(new BezierLine(lansareDown, parcare2))
//                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(lansareDown.getHeading(), parcare2.getHeading())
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
        launchSystem = new LaunchSystem(new Configuration(hardwareMap), LaunchSystem.redHiveUp);
        configuration.marco.setPosition(0.3);
        configuration.stopper.setPosition(holdBall);
        buildPaths();
    }

    @Override
    public void init_loop() {
        tilt = LimelightController.checkTilt(limelight, blue, telemetry);
        follower.update();
        double currentDist = launchSystem.returnDistance(follower.getPose());
        telemetry.addData("x: ", follower.getPose().getX());
        telemetry.addData("y: ", follower.getPose().getY());
        telemetry.addData("Distance: ", currentDist);
        telemetry.addData("Tilt: ", tilt);
        telemetry.update();
    }

    @Override
    public void loop() {
        follower.update();
        launchSystem.updateTurret(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());

        double currentDist = launchSystem.returnDistance(follower.getPose());
        angle = TeleBioRed.angleCalculator(currentDist);
        configuration.marco.setPosition(angle);
        autonomousPathUpdate();
        telemetry.addData("x: ", follower.getPose().getX());
        telemetry.addData("y: ", follower.getPose().getY());
        telemetry.addData("Angle:", angle);
        telemetry.addData("Velocity", "%.0f / %.0f",
                launchSystem.getVelocity(), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
        telemetry.addData("Launch Timer: ", launchTimer.seconds());
        telemetry.addData("Path State", pathState);
        telemetry.addData("Distance: ", currentDist);
        telemetry.update();
    }
    public void autonomousPathUpdate() {
        switch(pathState) {
            case 0:
                launchSystem.toggleTracking(); // on
                launchSystem.start(speedAuto);
                launchTimer.reset();
                hasStartedLaunch = true;
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy()) {
                    follower.update();
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        follower.followPath(collectGradina);
                        launchSystem.toggleTracking(); //off
                        setPathState(2);
                    }
                }
                break;
            case 2:
                if (!follower.isBusy()) {
                    hasStartedLaunch = false;
                    launchSystem.setGoalPose(LaunchSystem.redHiveDown);
                    follower.followPath(aruncareGradina);
                    launchSystem.toggleTracking(); // on
                    follower.setMaxPower(1);
                    setPathState(3);
                }
                break;
            case 3:
                if (!follower.isBusy()) {

                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()),  speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        follower.setMaxPower(1);
                        follower.followPath(floareA);
                        hasStartedLaunch = false;
                        setPathState(4);
                        launchSystem.toggleTracking();
                    }
                }
                break;
            case 4:
                if (!follower.isBusy()) {
                    follower.followPath(aruncareFloareA);
                    follower.setMaxPower(1);
                    hasStartedLaunch = false;
                    launchSystem.toggleTracking();
                    setPathState(5);
            }
                break;
            case 5:
                if (!follower.isBusy()) {

                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        follower.setMaxPower(1);
                        follower.followPath(parcare);
                        hasStartedLaunch = false;
                        //on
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
        speedAuto = 0.0656205*(x*x)+0.27891*x+1773.22671+35;
        LaunchSystem.idleVelocity = speedAuto;
        return speedAuto;
    }


    @Override
    public void start() {
        setPathState(0);
    }



    public static void speedCalculator(double x) {
        speedAuto = 0.0656205 * (x * x) + 0.27891 * x + 1773.22671 + 35;
        LaunchSystem.idleVelocity = speedAuto;
    }
    @Override
    public void stop(){
        TeleBioRed.startPose = follower.getPose();
    }

//    public void
}
