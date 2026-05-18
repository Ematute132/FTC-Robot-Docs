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
@Autonomous(name = "12-Red-Close", group = "Competition", preselectTeleOp = "TeleOp - Red")
class AutoRedClose : NextFTCOpMode() {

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
        Turret.alliance = Turret.Alliance.RED
    }

    override fun onStartButtonPressed() {
        follower.setStartingPose(Pose(122.952, 122.857, Math.toRadians(35.0)))
        buildPaths()

        val main = SequentialGroup(
            initCommands.midInit(),
            Delay(1.0),

            // Drive to initial score pose and shoot
            FollowPath(paths[0], true, 1.0),
            ShooterCommands.shootCommand(1.0),

            // intakeGate -> score cycle 1 (parallel race - intake while moving)
            ParallelRaceGroup(
                FollowPath(paths[1], true, 1.0),
                intakeAuto.autoIntakeNoGate(2.0)
            ),
            Delay(1.5),
            FollowPath(paths[2], true, 1.0),
            ShooterCommands.shootCommand(1.0),

            // intakeGate -> score cycle 2 (arrive first, then gate intake)
            FollowPath(paths[1], true, 1.0),
            intakeAuto.autoIntake(1.5),
            FollowPath(paths[2], true, 1.0),
            ShooterCommands.shootCommand(1.0),

            // intakeGate -> score cycle 3 (arrive first, then gate intake)
            FollowPath(paths[1], true, 1.0),
            intakeAuto.autoIntake(1.5),
            FollowPath(paths[2], true, 1.0),
            ShooterCommands.shootCommand(1.0),

            // intake2 -> final score (parallel race - intake while moving)
            ParallelRaceGroup(
                FollowPath(paths[3], true, 1.0),
                intakeAuto.autoIntakeNoGate(2.0)
            ),
            Delay(1.5),
            FollowPath(paths[4], true, 1.0),
            ShooterCommands.shootCommand(1.0)
        )
        main.schedule()
    }

    private fun buildPaths() {
        paths = arrayOf()

        val scorePose = follower.pathBuilder()
            .addPath(BezierLine(
                Pose(122.952, 122.857),
                Pose(84.000, 83.048)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(35.0), Math.toRadians(0.0))
            .build()

        val intakeGate = follower.pathBuilder()
            .addPath(BezierCurve(
                Pose(84.000, 83.048),
                Pose(94.095, 55.881),
                Pose(132.810, 54.119),
                Pose(133.238, 59.190)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(35.0))
            .build()

        val scorePoseGate = follower.pathBuilder()
            .addPath(BezierCurve(
                Pose(133.238, 59.190),
                Pose(93.381, 55.929),
                Pose(84.000, 83.048)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(35.0), Math.toRadians(0.0))
            .build()

        val intake2 = follower.pathBuilder()
            .addPath(BezierLine(
                Pose(84.000, 83.048),
                Pose(129.143, 83.429)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        val scorePoseFinal = follower.pathBuilder()
            .addPath(BezierLine(
                Pose(129.143, 83.429),
                Pose(84.524, 83.619)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(0.0), Math.toRadians(0.0))
            .build()

        paths += scorePose       // paths[0]
        paths += intakeGate      // paths[1] — reused 3 times
        paths += scorePoseGate   // paths[2] — reused 3 times
        paths += intake2         // paths[3]
        paths += scorePoseFinal  // paths[4]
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