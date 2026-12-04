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
@Autonomous(name = "Auto Red Up 3 test ")
public class AutoRedUp3test extends OpMode {

    private Follower follower;
    private Timer pathTimer;
    private int pathState = 0;
    private Limelight3A limelight;
    private boolean blue=false;
    private boolean tilt;
    private boolean okay1;
    private boolean okay2;


    private final Pose start = new Pose(55, 9, Math.toRadians(180));
    private final Pose garden = new Pose(8, 8, Math.toRadians(180));
    private final Pose verificationTiltPose1 = new Pose(47, 24, Math.toRadians(90));
    // daca nu s a rasturnat cosul recent filosim verificationTiltPose1 ca sa aruncam
    private final Pose launchDown =  new Pose(47, 118, Math.toRadians(90));
    // o folosim daca cosul sa rasturnat recent
    private final Pose launchDown1 =  new Pose(47, 118, Math.toRadians(180));

    private final Pose flower2 = new Pose(47, 132, Math.toRadians(90));
    //de aici si luam bile si tragem
    private final Pose flower1 = new Pose(10, 47, Math.toRadians(180));
    private final Pose launchUp = new Pose(49, 25, Math.toRadians(90));
    private final Pose collectPreload = new Pose(10, 100, Math.toRadians(-167));
    private final Pose launchPreload2 = new Pose(48, 25, Math.toRadians(90));
    private final Pose launchPreload1 = new Pose(48, 25, Math.toRadians(0));
    private final Pose parkingpoint = new Pose(9, 98, Math.toRadians(0));
    private final Pose parkingpoint1 = new Pose(9, 98, Math.toRadians(-175));

    private final Pose verificationTiltPosePreload = new Pose(20, 100, Math.toRadians(-120));

   /*
       start (lanseaza) -> garden (intake(1)); [collectGarden]
       garden(intake(0.1)) -> verificationTiltPose1(verifica tilt; if tilt trage; else !trage + se duce la launchDown + lanseaza); [verificationTiltGarden]
       verificationTiltPose1(intake(0.1) daca nu a tras sau (intake(0)) daca a tras) -> launchDown; [launchGarden]
       launchDown -> flower2 (intake(1), rampa jos) , (colectare+lansare); [flowerB]
       flower2 -> flower1(intake(1), rampa este deja jos ca mergem cu ea coborata); [flowerA]
       acum pe baza okay1 alege unde sa se duca sa lanseze ori Up ori Down
       okay1= false -> se duce launchDown; [launchDownFlowerA]
       okay1= true -> se duce launchUp; intervin 2 situatii: [launchUp1FlowerA]
            -a nimerit toate cele 8 bile in partea down ->
                 ramane in launchUp;
            -nu a nimerit toate cele 8 bile in partea down ->
                launchUp -> launchDown; [launchUp2FlowerA]
             (cele doua situatii sunt verificate prin conditia tilt)
       declaram okay2(verifica daca s-a rasturnat din prima cosul in zona down, este fals doar cand face [launchUp2FlowerA])
       acum iar sunt 2 posibilitati:
            -robotul este in [launchUp1FlowerA] (okay2=true)
            -robotul este in [launchUp2FlowerA] (a) sau in [launchDownFlowerA] (b) (okay2=false)
       -cand okay2= false:
       (a){ launchUp -> launchDown1; [launchUp2FlowerA]
       launchDown1 -> collectPreload; [collectPreloadTeam1]
       collectPreload -> parkingpoint1 [parking1]
          }

       (b){ launchDown1 -> collectPreload; [collectPreloadTeam1]
       collectPreload -> launchPreload1; [launchPreloadTeam1] (verificam daca este tilt ca sa aruncam + timer)
       launchPreload1  -> parkingpoint; [parking]
          }
       -cand okay2= true: {
        lunchUp -> collectPreload; [collectPreloadTeam2]
        collectPreload -> launchPreload2; [launchPreloadTeam2]
        launchPreload2 -> parkingpoint; [parking]
         }

         Am terminat*/







    private Configuration configuration;
    private boolean hasStartedLaunch = false;
    //    private boolean failsafe = false;
    private LaunchSystem launchSystem;

    private PathChain collectGarden, verificationTiltGarden, launchGarden,
            flowerB, flowerA, launchDownFlowerA, launchUp1FlowerA, launchUp2FlowerA,
            collectPreloadTeam1, collectPreloadTeam2, launchPreloadTeam1, launchPreloadTeam2,
            parking, parking1, parkingFromPreload1;

    private ElapsedTime launchTimer = new ElapsedTime();

    public void buildPaths() {
        collectGarden = follower.pathBuilder()
                .addPath(new BezierLine(start, garden))
                .addParametricCallback(0.5, () -> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(start.getHeading(), garden.getHeading())
                .build();
        verificationTiltGarden = follower.pathBuilder()
                .addPath(new BezierLine(garden, verificationTiltPose1))
//                .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(0.1))
//                .addParametricCallback(0.7, ()-> launchSystem.toggleTracking())
                .setLinearHeadingInterpolation(garden.getHeading(), verificationTiltPose1.getHeading())
                .build();

        launchGarden = follower.pathBuilder()
                .addPath(new BezierCurve(verificationTiltPose1, new Pose(22,43),
                        new Pose(27,109), launchDown))
                .setLinearHeadingInterpolation(verificationTiltPose1.getHeading(), launchDown.getHeading())
                .build();
        flowerB = follower.pathBuilder()
                .addPath(new BezierLine(launchDown, flower2))
                .setLinearHeadingInterpolation(launchDown.getHeading(), flower2.getHeading())
                .build();
        flowerA = follower.pathBuilder()
                .addPath(new BezierCurve(flower2, new Pose(19,101),
                        new Pose(45,37), flower1))
                .setLinearHeadingInterpolation(flower2.getHeading(), flower1.getHeading())
                .build();
// traseu pentru okay1= false
        launchDownFlowerA = follower.pathBuilder()
                .addPath(new BezierCurve( flower1, new Pose(36,41),
                        new Pose(23,108), launchDown1))
                .setLinearHeadingInterpolation(flower1.getHeading(), launchDown1.getHeading())
                .build();
// traseu pentru okay1= true si tilt
        launchUp1FlowerA = follower.pathBuilder()
                .addPath(new BezierLine(flower1, launchUp))
//                     .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(flower1.getHeading(), launchUp.getHeading())
                .build();
// traseu pentru okay1= true si !tilt
        launchUp2FlowerA = follower.pathBuilder()
                .addPath(new BezierCurve(launchUp, new Pose(11, 44),
                        new Pose(33, 119), launchDown1))
//                     .addParametricCallback(0.9, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
//                .addParametricCallback(0, ()-> configuration.intakeMotor.setPower(1))
                .setLinearHeadingInterpolation(launchUp.getHeading(), launchDown1.getHeading())
                .build();

        collectPreloadTeam1 = follower.pathBuilder()
                .addPath(new BezierCurve(launchDown1, new Pose(4,124), collectPreload))
                .addParametricCallback(0.8, () -> configuration.intakeMotor.setPower(1))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(launchDown1.getHeading(), collectPreload.getHeading())
                .build();
//okay12 true
        collectPreloadTeam2 = follower.pathBuilder()
                .addPath(new BezierCurve(launchUp, new Pose(13,40),
                        new Pose(20,89),
                        new Pose(65,99),
                        new Pose(0,126), collectPreload))
                .addParametricCallback(0.8, () -> configuration.intakeMotor.setPower(1))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(launchUp.getHeading(), collectPreload.getHeading())
                .build();

        launchPreloadTeam1 = follower.pathBuilder()
                .addPath(new BezierLine( collectPreload, launchPreload1))
                .setLinearHeadingInterpolation(collectPreload.getHeading(), launchPreload1.getHeading())
                .build();

        launchPreloadTeam2 = follower.pathBuilder()
                .addPath(new BezierLine( collectPreload, launchPreload2))
                .setLinearHeadingInterpolation(collectPreload.getHeading(), launchPreload2.getHeading())
                .build();

        parking = follower.pathBuilder()
                .addPath(new BezierCurve(launchPreload2,new Pose(18,29), parkingpoint))
//                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(launchPreload2.getHeading(), parkingpoint.getHeading())
                .build();

        parking1 = follower.pathBuilder()
                .addPath(new BezierCurve(collectPreload,new Pose(26,39), parkingpoint1))
//                .addParametricCallback(0.6, () -> configuration.intakeMotor.setPower(0))
//                    .addParametricCallback(0.5, () -> launchSystem.start(LaunchSystem.highVelocity, interval))
                .setLinearHeadingInterpolation(collectPreload.getHeading(), parkingpoint1.getHeading())
                .build();

        // Traseu separat pentru launchPreload1: aceleași coordonate ca launchPreload2,
        // dar orientare diferită (0 grade), deci trebuie construit de la această Pose.
        parkingFromPreload1 = follower.pathBuilder()
                .addPath(new BezierCurve(launchPreload1, new Pose(18,29), parkingpoint))
                .setLinearHeadingInterpolation(launchPreload1.getHeading(), parkingpoint.getHeading())
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            // Lansare initiala -> colectare din gradina
            case 0:
                launchSystem.toggleTracking();
                launchSystem.start(TeleBioRed.speed);
                hasStartedLaunch = true;
                launchTimer.reset();
                setPathState(1);
                break;

            case 1:
                if (!follower.isBusy()) {
                    if (launchSystem.update(
                            launchSystem.returnDistance(follower.getPose()),
                            speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        follower.followPath(collectGarden);
                        setPathState(2);
                    }
                }
                break;

            // Gradina -> pozitia de verificare a tilt-ului
            case 2:
                if (!follower.isBusy()) {
                    hasStartedLaunch = false;
                    follower.followPath(verificationTiltGarden);
                    follower.setMaxPower(1);
                    setPathState(3);
                }
                break;

            // Daca tilt este detectat, trage aici; apoi merge spre launchDown.
            // Daca nu, merge direct spre launchDown si trage acolo.
            case 3:
                if (!follower.isBusy()) {
                    if (tilt) {
                        if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                            launchSystem.start(TeleBioRed.speed);
                            hasStartedLaunch = true;
                        }
                        if (launchSystem.update(
                                launchSystem.returnDistance(follower.getPose()),
                                speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                            hasStartedLaunch = false;
                            follower.followPath(launchGarden);
                            okay1 = false;
                            setPathState(4);
                        }
                    } else {
                        follower.followPath(launchGarden);
                        okay1 = true;
                        setPathState(4);
                    }
                    follower.setMaxPower(1);
                }
                break;

            // Ajunge la launchDown si lanseaza
            case 4:
                if (!follower.isBusy()) {
                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(
                            launchSystem.returnDistance(follower.getPose()),
                            speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        hasStartedLaunch = false;
                        launchSystem.toggleTracking();
                        follower.followPath(flowerB);
                        follower.setMaxPower(1);
                        setPathState(5);
                    }
                }
                break;

            // launchDown -> flower2 -> flower1
            case 5:
                if (!follower.isBusy()) {
                    follower.followPath(flowerA);
                    follower.setMaxPower(1);
                    setPathState(6);
                }
                break;

            // Alegem pozitia de lansare in functie de okay1
            case 6:
                if (!follower.isBusy()) {
                    if (!okay1) {
                        follower.followPath(launchDownFlowerA);
                        setPathState(7);
                    } else {
                        follower.followPath(launchUp1FlowerA);
                        setPathState(8);
                    }
                    follower.setMaxPower(1);
                }
                break;

            // okay1=false: flower1 -> launchDown1
            case 7:
                if (!follower.isBusy()) {
                    okay2 = false;
                    follower.followPath(collectPreloadTeam1);
                    follower.setMaxPower(1);
                    setPathState(9);
                }
                break;

            // okay1=true: flower1 -> launchUp; verificam daca toate bilele au ajuns jos
            case 8:
                if (!follower.isBusy()) {
                    if (tilt) {
                        okay2 = true;
                        follower.followPath(collectPreloadTeam2);
                        setPathState(10);
                    } else {
                        okay2 = false;
                        follower.followPath(launchUp2FlowerA);
                        setPathState(81);
                    }
                    follower.setMaxPower(1);
                }
                break;

            // launchUp -> launchDown1, apoi colectam preload-ul
            case 81:
                if (!follower.isBusy()) {
                    follower.followPath(collectPreloadTeam1);
                    follower.setMaxPower(1);
                    setPathState(9);
                }
                break;

            // Colectare preload din launchDown1
            case 9:
                if (!follower.isBusy()) {
                    if (okay1 && !okay2) {
                        // Ramura launchUp2FlowerA: collectPreload -> parkingpoint1
                        follower.followPath(parking1);
                        setPathState(-1);
                    } else {
                        // Ramura launchDownFlowerA: collectPreload -> launchPreload1
                        follower.followPath(launchPreloadTeam1);
                        setPathState(11);
                    }
                    follower.setMaxPower(1);
                }
                break;

            // okay2=true: launchUp -> collectPreload -> launchPreload2
            case 10:
                if (!follower.isBusy()) {
                    follower.followPath(launchPreloadTeam2);
                    follower.setMaxPower(1);
                    setPathState(12);
                }
                break;

            // launchPreload1: lansam daca tilt este detectat, apoi parcam
            case 11:
                if (!follower.isBusy()) {
                    if (tilt) {
                        if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                            launchSystem.start(TeleBioRed.speed);
                            hasStartedLaunch = true;
                        }
                        if (launchSystem.update(
                                launchSystem.returnDistance(follower.getPose()),
                                speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                            hasStartedLaunch = false;
                            follower.followPath(parkingFromPreload1);
                            follower.setMaxPower(1);
                            setPathState(13);
                        }
                    } else {
                        follower.followPath(parkingFromPreload1);
                        follower.setMaxPower(1);
                        setPathState(13);
                    }
                }
                break;

            // launchPreload2: lansare, apoi parcare
            case 12:
                if (!follower.isBusy()) {
                    if (!launchSystem.isLaunching() && !hasStartedLaunch) {
                        launchSystem.start(TeleBioRed.speed);
                        hasStartedLaunch = true;
                    }
                    if (launchSystem.update(
                            launchSystem.returnDistance(follower.getPose()),
                            speedCalculatorAuto(launchSystem.returnDistance(follower.getPose())))) {
                        hasStartedLaunch = false;
                        follower.followPath(parking);
                        follower.setMaxPower(1);
                        setPathState(13);
                    }
                }
                break;

            case 13:
                if (!follower.isBusy()) {
                    setPathState(-1);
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
        tilt = LimelightController.checkTilt(limelight, blue, telemetry);
        double currentDist = launchSystem.returnDistance(follower.getPose());
//        TeleBioRed.speedCalculator(currentDist);
        configuration.marco.setPosition(TeleBioRed.angleCalculator(currentDist));
        autonomousPathUpdate();
        telemetry.addData("okay1: ", okay1);
        telemetry.addData("okay2: ", okay2);
        telemetry.addData("Tilt: ", tilt);
        telemetry.addData("Path State", pathState);
        telemetry.addData("Distance: ", currentDist);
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