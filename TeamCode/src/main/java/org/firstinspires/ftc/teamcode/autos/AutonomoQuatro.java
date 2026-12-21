package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerCollect.FlowerCollect;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelAdvanced.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer.Transfer;

import java.util.concurrent.TimeUnit;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "AutonomoQuatro", group = "Autonomous")
public class AutonomoQuatro extends LinearOpMode {
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Flywheel flywheel;
    private FlowerCollect flower;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(58, 8.8247, 90);
    private final Pose point1 = poseFactory.of(57.8137, 9.1509, 90);
    private final Pose point2Start = poseFactory.of(57.8137, 9.1509, 90);
    private final Pose point2 = poseFactory.of(36.3311, 8.8402, 180);
    private final Pose point2Control1 = poseFactory.of(56.9216, 20.255, 0);
    private final Pose point3Start = poseFactory.of(36.3311, 8.8402, 180);
    private final Pose point3 = poseFactory.of(9.5422, 8.5222, 180);
    private final Pose point4Start = poseFactory.of(9.5422, 8.5222, 180);
    private final Pose point4 = poseFactory.of(32.9914, 126.1403, 303);
    private final Pose point4Control1 = poseFactory.of(37.0436, 85.2036, 0);
    private final Pose point5Start = poseFactory.of(32.9914, 126.1403, 300);
    private final Pose point5 = poseFactory.of(47.1312, 120.7048, 90);
    private final Pose point5Control1 = poseFactory.of(46.6106, 114.4685, 0);
    private final Pose point6Start = poseFactory.of(47.1312, 120.7048, 90);
    private final Pose point6 = poseFactory.of(46.7759, 125.9383, 90);
    private final Pose point7Start = poseFactory.of(46.7759, 125.9383, 90);
    private final Pose point7 = poseFactory.of(33.7006, 125.5079, 303);
    private final Pose point7Control1 = poseFactory.of(48.9397, 112.4579, 0);
    private final Pose point8Start = poseFactory.of(33.7006, 125.5079, 303);
    private final Pose point8 = poseFactory.of(14.834, 101.0164, 180);
    private final Pose point9Start = poseFactory.of(14.834, 101.0164, 180);
    private final Pose point9 = poseFactory.of(8.2283, 100.9673, 180);
    private final Pose point10Start = poseFactory.of(8.2283, 100.9673, 180);
    private final Pose point10 = poseFactory.of(35.2855, 12.3279, 60);
    private final Pose point11Start = poseFactory.of(35.2855, 12.3279, 60);
    private final Pose point11 = poseFactory.of(23.1927, 47.4983, 180);
    private final Pose point12Start = poseFactory.of(23.1927, 47.4983, 180);
    private final Pose point12 = poseFactory.of(15.5659, 47.7848, 180);
    private final Pose point13Start = poseFactory.of(15.5659, 47.7848, 180);
    private final Pose point13 = poseFactory.of(34.6871, 12.3706, 60);
    private final Pose point14Start = poseFactory.of(34.6871, 12.3706, 60);
    private final Pose point14 = poseFactory.of(8.5735, 92.17, 0);

    private Command pause(long millis) {
        return waitMs(millis / 1000.0);
    }

    private Command setIntake(boolean on) {
        return instant(() -> { if (on) intake.onMotor(); else intake.offMotor(); });
    }

    private Command setTransfer(boolean on) {
        return instant(() -> transfer.run(on));
    }

    private Command setFlowerOpen() { return instant(flower::setOpen); }
    private Command setFlowerClosed() { return instant(flower::setClosed); }
    private Command feedFor(long millis) {
        return sequential(setTransfer(true), pause(millis), setTransfer(false));
    }

    public Command autoRoutine() {
        return sequential(
                setTransfer(false), setIntake(false),
                follow(follower, path1()), setIntake(true), setTransfer(true), pause(1500), setTransfer(false),
                follow(follower, path2()), setTransfer(false),
                follow(follower, path3()),
                follow(follower, path4()), feedFor(1500),
                setFlowerOpen(), follow(follower, path5()),
                follow(follower, path6()), pause(1000),
                setFlowerClosed(), follow(follower, path7()), feedFor(1500),
                follow(follower, path8()), setTransfer(false),
                follow(follower, path9()),
                follow(follower, path10()), setIntake(true), feedFor(1500),
                setTransfer(false), setFlowerOpen(), follow(follower, path11()),
                follow(follower, path12()), setIntake(true), pause(1000),
                setFlowerClosed(), follow(follower, path13()), feedFor(1500),
                follow(follower, path14()), setIntake(false), setTransfer(false)
        );
    }

    @Override
    public void runOpMode() {
        OpModeStorage.clearAutonomousPose();
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap, telemetry);
        transfer = new Transfer(hardwareMap, telemetry);
        flywheel = new Flywheel(hardwareMap, telemetry);
        flower = new FlowerCollect(hardwareMap, telemetry, true);
        boolean started = false;
        try {
            intake.offMotor();
            transfer.offMotor();
            flower.setClosed();
            flywheel.run(Flywheel.BASE_RPM);
            follower.setPose(start);
            follower.update();
            waitForStart();
            if (isStopRequested()) return;
            started = true;
            schedule(autoRoutine());
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
                flywheel.run(Flywheel.BASE_RPM);
                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());
                telemetry.addData("Shooter RPM", flywheel.getRPM());
                if (follower.currentPath() != null) {
                    telemetry.addData("Distancia restante", follower.distanceToEndpoint());
                    telemetry.addData("Path", follower.pathIndex());
                }
                telemetry.update();
                idle();
            }
        } finally {
            Scheduler.reset();
            intake.offMotor();
            transfer.offMotor();
            flywheel.stopMotors();
            if (started) {
                follower.localizer.update();
                OpModeStorage.saveAutonomousPose(follower.pose());
            }
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    public Path path1() { return Paths.line(start, point1).linear(start, point1); }
    public Path path2() { return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2); }
    public Path path3() { return Paths.line(point3Start, point3).linear(point3Start, point3); }
    public Path path4() { return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4); }
    public Path path5() { return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5); }
    public Path path6() { return Paths.line(point6Start, point6).linear(point6Start, point6); }
    public Path path7() { return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7); }
    public Path path8() { return Paths.line(point8Start, point8).linear(point8Start, point8); }
    public Path path9() { return Paths.line(point9Start, point9).linear(point9Start, point9); }
    public Path path10() { return Paths.line(point10Start, point10).linear(point10Start, point10); }
    public Path path11() { return Paths.line(point11Start, point11).linear(point11Start, point11); }
    public Path path12() { return Paths.line(point12Start, point12).linear(point12Start, point12); }
    public Path path13() { return Paths.line(point13Start, point13).linear(point13Start, point13); }
    public Path path14() { return Paths.line(point14Start, point14).linear(point14Start, point14); }
}