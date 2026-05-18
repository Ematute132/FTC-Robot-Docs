package org.firstinspires.ftc.teamcode.Autonomoous.Red

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.geometry.BezierCurve
import com.pedropathing.geometry.BezierLine
import com.pedropathing.geometry.Pose
import com.pedropathing.paths.PathChain
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import dev.nextftc.core.commands.delays.Delay
import dev.nextftc.core.commands.groups.ParallelRaceGroup
import dev.nextftc.core.commands.groups.SequentialGroup
import dev.nextftc.core.components.BindingsComponent
import dev.nextftc.core.components.SubsystemComponent
import dev.nextftc.extensions.pedro.FollowPath
import dev.nextftc.extensions.pedro.PedroComponent
import dev.nextftc.extensions.pedro.PedroComponent.Companion.follower
import dev.nextftc.ftc.NextFTCOpMode
import dev.nextftc.ftc.components.BulkReadComponent
import org.firstinspires.ftc.teamcode.Lower.Drive.Drive
import org.firstinspires.ftc.teamcode.Lower.Gate.Gate
import org.firstinspires.ftc.teamcode.Lower.Intake.Intake
import org.firstinspires.ftc.teamcode.Next.Shooter.FlyWheel
import org.firstinspires.ftc.teamcode.Next.Shooter.Turret
import org.firstinspires.ftc.teamcode.Shooter.Hood.Hood
import org.firstinspires.ftc.teamcode.Systems.Command
import org.firstinspires.ftc.teamcode.Systems.ShooterCommands
import org.firstinspires.ftc.teamcode.Systems.initCommands
import org.firstinspires.ftc.teamcode.Systems.intakeAuto
import org.firstinspires.ftc.teamcode.pedroPathing.Constants

@Configurable
@Autonomous(name = "12-Red-Far", group = "Competition", preselectTeleOp = "TeleOp - Red")
class AutoRed21 : NextFTCOpMode() {

    init {
        addComponents(
            PedroComponent(Constants::createFollower),
            SubsystemComponent(
                Drive, Intake, Gate, FlyWheel, Turret, Hood
            ),
            BulkReadComponent, BindingsComponent
        )
    }

    private var paths: Array<PathChain> = arrayOf()

    override fun onInit() {

    }
    override fun onStartButtonPressed() {
        Turret.alliance = Turret.Alliance.RED
        follower.setStartingPose(Pose(87.000, 9.000, Math.toRadians(0.0)))
        buildPaths()

        val main = SequentialGroup(
            initCommands.farInit(),
            Delay(1.0),
            ShooterCommands.shootCommand(1.0),
            ParallelRaceGroup(
                FollowPath(paths[0], true, 1.0),
                intakeAuto.autoIntakeNoGate(5.0)
            ),
            intakeAuto.autoIntakeNoGate(1.0),
            FollowPath(paths[1], true, 1.0),
            Delay(1.0),
            ShooterCommands.shootCommand(1.0),
            ParallelRaceGroup(
                FollowPath(paths[2], true, 1.0),
                intakeAuto.autoIntakeNoGate(5.0)
            ),
            FollowPath(paths[3], true, 1.0),
            Delay(1.0),
            ShooterCommands.shootCommand(1.0),
            ParallelRaceGroup(
                FollowPath(paths[4], true, 1.0),
                intakeAuto.autoIntakeNoGate(5.0)
            ),
            FollowPath(paths[5], true, 1.0),
            Delay(1.0),
            ShooterCommands.shootCommand(1.0),
            ParallelRaceGroup(
                FollowPath(paths[6], true, 1.0),
                intakeAuto.autoIntakeNoGate(5.0)
            ),
            FollowPath(paths[7], true, 1.0),
            Delay(1.0),
            ShooterCommands.shootCommand(1.0),

            FollowPath(paths[8], true, 1.0)
        )
        main.schedule()
    }

    private fun buildPaths() {
        paths = arrayOf()

        val intake1 = follower.pathBuilder()
            .addPath(BezierLine(Pose(87.000, 9.000), Pose(134.000, 9.000)))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        val scorePose1 = follower.pathBuilder()
            .addPath(BezierLine(Pose(134.000, 9.000), Pose(87.000, 9.000)))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        val intake2 = follower.pathBuilder()
            .addPath(BezierCurve(
                Pose(87.000, 9.000),
                Pose(87.690, 37.762),
                Pose(131.810, 36.048)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        val scorePose2 = follower.pathBuilder()
            .addPath(BezierLine(Pose(131.810, 36.048), Pose(87.000, 9.000)))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        val intake3 = follower.pathBuilder()
            .addPath(BezierLine(Pose(87.000, 9.000), Pose(134.000, 17.000)))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(-2.0))
            .build()

        val scorePose3 = follower.pathBuilder()
            .addPath(BezierLine(Pose(134.000, 17.000), Pose(87.000, 9.000)))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        val intake4 = follower.pathBuilder()
            .addPath(BezierLine(Pose(87.000, 9.000), Pose(134.000, 9.000)))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        val scorePose4 = follower.pathBuilder()
            .addPath(BezierLine(Pose(134.000, 9.000), Pose(87.000, 9.000)))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        val leave = follower.pathBuilder()
            .addPath(BezierLine(Pose(88.000, 7.810), Pose(109.714, 7.810)))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        paths += intake1    // paths[0]
        paths += scorePose1 // paths[1]
        paths += intake2    // paths[2]
        paths += scorePose2 // paths[3]
        paths += intake3    // paths[4]
        paths += scorePose3 // paths[5]
        paths += intake4    // paths[6]
        paths += scorePose4 // paths[7]
        paths += leave      // paths[8]
    }

    override fun onUpdate() {
        Drive.update()
        telemetry.addData("pose", follower.pose)
        telemetry.update()
    }

    override fun onStop() {
        initCommands.autoStop().schedule()
        Turret.alliance = Turret.Alliance.RED
        Command.autoPose = follower.pose
        Turret.savePosition()
    }
}