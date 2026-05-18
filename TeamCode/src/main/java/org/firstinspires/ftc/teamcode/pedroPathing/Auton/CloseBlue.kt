package org.firstinspires.ftc.teamcode.Autonomoous.Blue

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
@Autonomous(name = "8-Blue-Close", group = "Competition", preselectTeleOp = "TeleOp - Blue")
class AutoBlueClose8 : NextFTCOpMode() {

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
        Turret.alliance = Turret.Alliance.BLUE
    }

    override fun onStartButtonPressed() {
        follower.setStartingPose(Pose(21.714, 124.190, Math.toRadians(144.0)))
        buildPaths()

        val main = SequentialGroup(
            initCommands.midInit(),
            Delay(1.0),

            // Drive to initial score pose and shoot
            FollowPath(paths[0], true, 1.0),
            ShooterCommands.shootCommand(1.0),

            // intake1 -> scorePose2
            ParallelRaceGroup(
                FollowPath(paths[1], true, 1.0),
                intakeAuto.autoIntakeNoGate(2.0)
            ),
            Delay(1.5),
            FollowPath(paths[2], true, 1.0),
            ShooterCommands.shootCommand(1.0),

            // intake2 -> scorePose3
            ParallelRaceGroup(
                FollowPath(paths[3], true, 1.0),
                intakeAuto.autoIntakeNoGate(2.0)
            ),
            Delay(1.5),
            FollowPath(paths[4], true, 1.0),
            ShooterCommands.shootCommand(1.0),

            // intake3 -> scorePose4
            ParallelRaceGroup(
                FollowPath(paths[5], true, 1.0),
                intakeAuto.autoIntakeNoGate(2.0)
            ),
            Delay(1.5),
            FollowPath(paths[6], true, 1.0),
            ShooterCommands.shootCommand(1.0),

            // leave
            FollowPath(paths[7], true, 1.0)
        )
        main.schedule()
    }

    private fun buildPaths() {
        paths = arrayOf()

        val scorePose1 = follower.pathBuilder()
            .addPath(BezierLine(
                Pose(21.714, 124.190),
                Pose(56.190, 87.238)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(144.0), Math.toRadians(180.0))
            .build()

        val intake1 = follower.pathBuilder()
            .addPath(BezierCurve(
                Pose(56.190, 87.238),
                Pose(34.571, 82.357),
                Pose(13.714, 83.476)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))
            .build()

        val scorePose2 = follower.pathBuilder()
            .addPath(BezierLine(
                Pose(13.714, 83.476),
                Pose(56.000, 87.000)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))
            .build()

        val intake2 = follower.pathBuilder()
            .addPath(BezierCurve(
                Pose(56.000, 87.000),
                Pose(50.262, 58.000),
                Pose(15.667, 60.238)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))
            .build()

        val scorePose3 = follower.pathBuilder()
            .addPath(BezierCurve(
                Pose(15.667, 60.238),
                Pose(49.262, 58.952),
                Pose(56.000, 87.000)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))
            .build()

        val intake3 = follower.pathBuilder()
            .addPath(BezierCurve(
                Pose(56.000, 87.000),
                Pose(51.952, 30.071),
                Pose(14.667, 34.762)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))
            .build()

        val scorePose4 = follower.pathBuilder()
            .addPath(BezierLine(
                Pose(14.667, 34.762),
                Pose(56.000, 87.000)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))
            .build()

        val leave = follower.pathBuilder()
            .addPath(BezierLine(
                Pose(56.000, 87.000),
                Pose(55.524, 33.714)
            ))
            .setLinearHeadingInterpolation(Math.toRadians(180.0), Math.toRadians(180.0))
            .build()

        paths += scorePose1  // paths[0]
        paths += intake1     // paths[1]
        paths += scorePose2  // paths[2]
        paths += intake2     // paths[3]
        paths += scorePose3  // paths[4]
        paths += intake3     // paths[5]
        paths += scorePose4  // paths[6]
        paths += leave       // paths[7]
    }

    override fun onUpdate() {
        Drive.update()
        telemetry.addData("pose", follower.pose)
        telemetry.update()
    }

    override fun onStop() {
        initCommands.autoStop().schedule()
        Turret.alliance = Turret.Alliance.BLUE
        Command.autoPose = follower.pose
        Turret.savePosition()
    }
}