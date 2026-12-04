//package org.firstinspires.ftc.teamcode.comp.auto.biobuzz;
//
//import static org.firstinspires.ftc.teamcode.configs.LaunchSystem.holdBall;
//
//import com.bylazar.configurables.annotations.Configurable;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.geometry.BezierCurve;
//import com.pedropathing.geometry.BezierLine;
//import com.pedropathing.geometry.Pose;
//import com.pedropathing.paths.PathChain;
//import com.pedropathing.util.Timer;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.teamcode.configs.Configuration;
//import org.firstinspires.ftc.teamcode.configs.LaunchSystem;
//import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
//import org.firstinspires.ftc.teamcode.comp.tele.TeleBioRed;
//@Configurable
//@Autonomous(name = "Auto Red 🔴 Up Full w/o Preload")
//public class AutoRedUp2 extends OpMode {
//
//    private Follower follower;
//    private Timer pathTimer;
//    private int pathState = 0;
//    static double speedAuto;
//    //    private final Pose startPose = new Pose(9, 9, Math.toRadians(180));
////    private final Pose scorePose = new Pose(83, 21, Math.toRadians(70));
////    private final Pose lineup = new Pose(132, 35.5, Math.toRadians(0));
////    private final Pose pickupPose = new Pose(125, 35.5, Math.toRadians(0));
////    private final Pose bottomPose = new Pose(135, 9.5, Math.toRadians(0)); // x 135
////    private final Pose gatePickup = new Pose(135, 20, Math.toRadians(0));
//    private double angle=0;
//    private final Pose start = new Pose(55, 9, Math.toRadians(180));
//    private final Pose garden  = new Pose(7, 6, Math.toRadians(180));
//    private final Pose launchDown =  new Pose(47, 125, Math.toRadians(118));
//    private final Pose flower2 = new Pose(47,132, Math.toRadians(98));
//    private final Pose flower1  = new Pose(10,47, Math.toRadians(180));
//    private final Pose launchUp  = new Pose(49,25, Math.toRadians(90));
//    private final Pose parking1 = new Pose(8, 93, Math.toRadians(-90));
//
//
//
//    private Configuration configuration;
//    private boolean hasStartedLaunch = false;
//    //    private boolean failsafe = false;
//    private LaunchSystem launchSystem;
//    private PathChain collectGarden, launchGarden, flowerB,//la floareB ia si bile le si arunca
//            flowerA,launchflowerA, parking;
//
//    private ElapsedTime launchTimer = new ElapsedTime();
//
//    public void buildPaths() {
//        collectGarden = follower.pathBuilder()
//                .addPath(new BezierLine(start, garden))
//                .addParametricCallback(0.5, () -> configuration.intakeMotor.setPower(1))
//                .setLinearHeadingInterpolation(start.getHeading(), garden.getHeading())
//                .build();
//
//        launchGarden = follower.pathBuilder()
//                .addPath(new BezierCurve(garden, new Pose(22, 43), new Pose(27,109), launchDown))
////                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0.1))
//                .setLinearHeadingInterpolation(garden.getHeading(), launchDown.getHeading())
//                .build();
//        flowerB = follower.pathBuilder()
//                .addPath(new BezierLine(launchDown, flower2))
////                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(1))
//                .setLinearHeadingInterpolation(launchDown.getHeading(), flower2.getHeading())
//                .build();
//
//        flowerA = follower.pathBuilder()
//                .addPath(new BezierCurve(flower2, new Pose(16, 102), new Pose(45, 37), flower1))
//                .addParametricCallback(0.7, () -> configuration.intakeMotor.setPower(1))
////                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .setLinearHeadingInterpolation(flower2.getHeading(), flower1.getHeading())
//                .build();
//        launchflowerA = follower.pathBuilder()
//                .addPath(new BezierLine(flower1, launchUp))
////                    .addTemporalCallback(2000, () ->{
////                        failsafe = true;
////                    })
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0.1))
//                .setLinearHeadingInterpolation(flower1.getHeading(), launchUp.getHeading())
//                .build();
//
//        parking = follower.pathBuilder()
//                .addPath(new BezierCurve(launchUp, new Pose(24, 44) ,parking1))
////                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
////                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0))
//                .setLinearHeadingInterpolation(launchUp.getHeading(), parking1.getHeading())
//                .build();
//    }
//    @Override
//    public void loop() {
//        follower.update();
//        launchSystem.updateTurret(follower.getPose(), follower.getVelocity().getXComponent(), follower.getVelocity().getYComponent());
//
//        double currentDist = launchSystem.returnDistance(follower.getPose());
//        angle = TeleBioRed.angleCalculator(currentDist);
//        configuration.marco.setPosition(angle);
//        autonomousPathUpdate();
//        telemetry.addData("x: ", follower.getPose().getX());
//        telemetry.addData("y: ", follower.getPose().getY());
//        telemetry.addData("Angle:", angle);
//        telemetry.addData("Velocity", "%.0f / %.0f",
//                launchSystem.getVelocity(), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
//        telemetry.addData("Launch Timer: ", launchTimer.seconds());
//        telemetry.addData("Path State", pathState);
//        telemetry.addData("Distance: ", currentDist);
//        telemetry.update();
//    }
//    public void autonomousPathUpdate() {
//        switch(pathState) {
//            case 0:
//                launchSystem.toggleTracking(); // on
//                launchSystem.start(speedAuto);
//                launchTimer.reset();
//                hasStartedLaunch = true;
//                setPathState(1);
//                break;
//            case 1:
//                if (!follower.isBusy()) {
//                    follower.update();
//                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
//                        follower.followPath(collectGarden);
//                        launchSystem.toggleTracking(); //off
//                        setPathState(2);
//                    }
//                }
//                break;
//            case 2:
//                if (!follower.isBusy()) {
//                    hasStartedLaunch = false;
//                    launchSystem.setGoalPose(LaunchSystem.redHiveDown);
//                    follower.followPath(launchGarden);
//                    launchSystem.toggleTracking(); // on
//                    follower.setMaxPower(1);
//                    setPathState(3);
//                }
//                break;
//            case 3:
//                if (!follower.isBusy()) {
//
//                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
//                        launchSystem.start(speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
//                        hasStartedLaunch = true;
//                    }
//                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()),  speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
//                        follower.setMaxPower(1);
//                        follower.followPath(flowerB);
//                        hasStartedLaunch = false;
//                        setPathState(4);
////                      launchSystem.toggleTracking(); (acum il am tot pornit)
//// am comentat pt ca imi trebuie activ foarte repede
//                    }
//                }
//                break;
//            case 4:
//                if (!follower.isBusy()) {
//                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
//                        launchSystem.start(speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
//                        hasStartedLaunch = true;
//                    }
//                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
//                        follower.setMaxPower(1);
//                        follower.followPath(flowerA);
//                        hasStartedLaunch = false;
//                        setPathState(5);
//                        launchSystem.toggleTracking();//off
//                    }
//                }
//                break;
//            case 5:
//                if (!follower.isBusy()) {
//                    follower.followPath(launchflowerA);
//                    setPathState(6);
//                    launchSystem.toggleTracking();//on
//
//                }
//                break;
//            case 6:
//                if (!follower.isBusy()) {
//                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
//                        launchSystem.start(speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())));
//                        hasStartedLaunch = true;
//                    }
//                    if (launchSystem.update(launchSystem.returnDistance(follower.getPose()), speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
//                        follower.setMaxPower(1);
//                        follower.followPath(parking);
//                        hasStartedLaunch = false;
//                        setPathState(-1);
//                        launchSystem.toggleTracking();//off
//                    }
//                }
//                break;
//
//
//        }
//    }
//
//    public void setPathState(int state) {
//        pathState = state;
//        pathTimer.resetTimer();
//    }
//    public static double speedCalculatorAuto(double x) {
//        speedAuto = 0.00536*x*x*x*x-0.967733*x*x*x+64.286*x*x-1853.90667*x+21397;
//        LaunchSystem.idleVelocity = speedAuto;
//        return speedAuto;
//    }
//    @Override
//    public void init() {
//        pathTimer = new Timer();
//        follower = Constants.createFollower(hardwareMap);
//        follower.setStartingPose(start);
//        launchSystem = new LaunchSystem(new Configuration(hardwareMap), LaunchSystem.redHiveUp);
//        configuration.marco.setPosition(0.3);
//        configuration.stopper.setPosition(holdBall);
//        buildPaths();
//    }
//
//    @Override
//    public void init_loop() {
//        follower.update();
//        double currentDist = launchSystem.returnDistance(follower.getPose());
//        telemetry.addData("x: ", follower.getPose().getX());
//        telemetry.addData("y: ", follower.getPose().getY());
//        telemetry.addData("Distance: ", currentDist);
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//        setPathState(0);
//    }
//
//
//
//    public static void speedCalculator(double x) {
//        speedAuto = 0.00536*x*x*x*x-0.967733*x*x*x+64.286*x*x-1853.90667*x+21397+35;
//        LaunchSystem.idleVelocity = speedAuto;
//    }
//    @Override
//    public void stop(){
//        TeleBioRed.startPose = follower.getPose();
//    }
//
////    public void
//}
