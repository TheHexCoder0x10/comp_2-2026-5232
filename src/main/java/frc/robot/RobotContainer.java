// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import java.io.IOException;

import org.json.simple.parser.ParseException;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.generated.Comp2TunerConstants;
import frc.robot.subsystems.Auto;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooting;

public class RobotContainer {
        private double MaxSpeed = 1.0 * Comp2TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts
                                                                                                 // desired top
                                                                                                 // speed
        private double MaxAngularRate = RotationsPerSecond.of(1.0).in(RadiansPerSecond); // 3/4 of a rotation per second
                                                                                         // max angular velocity

        /* Setting up bindings for necessary control of the swerve drive platform */
        private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
                        .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
                        .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive
                                                                                 // motors
        private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
        private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
        private SendableChooser<Command> autochooser;
        private final SendableChooser<String> chooser = new SendableChooser<>();
        private final Telemetry logger = new Telemetry(MaxSpeed);

        private final CommandXboxController joystick = new CommandXboxController(0);

        public final CommandSwerveDrivetrain drivetrainSubsystem = Comp2TunerConstants.createDrivetrain();

        // private final Vision visionSubsystem = new Vision(drivetrainSubsystem);
        private final Auto autoSubsystem = new Auto(drivetrainSubsystem);
        // private final Aiming aimingSubsystem = new Aiming(drivetrainSubsystem,
        // drive);
        private final Intake intakeSubsystem = new Intake();;

        private final Shooting shooterSubsystem = new Shooting();

        public RobotContainer() {
                WaitCommand m = new WaitCommand(5);
                NamedCommands.registerCommand("IntakeDown", intakeSubsystem.intakeDown());
                NamedCommands.registerCommand("IntakeUp", intakeSubsystem.intakeUp());
                NamedCommands.registerCommand("shoot", shooterSubsystem.shootOut());
                NamedCommands.registerCommand("StopShooting",
                                new SequentialCommandGroup(m, shooterSubsystem.stopShooting()));
                configureBindings();
                // method in auto subsystem to pick which auto to run and return string for it
                autochooser = AutoBuilder.buildAutoChooser();
                chooser.setDefaultOption("default", autoSubsystem.pickAuto());
                chooser.addOption("left", "Left auto");
                chooser.addOption("right", "Right auto");
                chooser.addOption("Middle to right", "Middle to right");
                chooser.addOption("Middle to left", "Middle to left");
                SmartDashboard.putData(chooser);
                try {
                        AutoBuilder.pathfindThenFollowPath(PathPlannerPath.fromPathFile(autoSubsystem.pickAuto()),
                                        new PathConstraints(6, 3, 3, 9));
                } catch (FileVersionException | IOException | ParseException e) {
                        // TODO Auto-generated catch block
                        e.printStackTrace();
                }
        }

        private void configureBindings() {
                // Note that X is defined as forward according to WPILib convention,
                // and Y is defined as to the left according to WPILib convention.

                drivetrainSubsystem.setDefaultCommand(
                                // Drivetrain will execute this command periodically

                                drivetrainSubsystem.applyRequest(() -> drive
                                                .withVelocityX(-joystick.getLeftY() * MaxSpeed)// xAxisRateLimiter.calculate(-joystick.getLeftY())
                                                                                               // * MaxSpeed) // Drive
                                                                                               // forward
                                                                                               // with negative Y
                                                                                               // (forward)
                                                .withVelocityY(-joystick.getLeftX() * MaxSpeed)// yAxisRateLimiter.calculate(-joystick.getLeftX())
                                                                                               // * MaxSpeed) // Drive
                                                                                               // left with
                                                                                               // negative X (left)
                                                .withRotationalRate(joystick.getRightX() * MaxAngularRate)// rotationRateLimiter.calculate(-joystick.getRightX())
                                                                                                          // *
                                                                                                          // MaxAngularRate)
                                                                                                          // // Drive
                                                                                                          // counterclockwise
                                                                                                          // with
                                                                                                          // NOT
                                                                                                          // NEGATIVE!
                                                                                                          // POSITIVE
                                                                                                          // X
                                                                                                          // (right)
                                ));

                // Idle while the robot is disabled. This ensures the configured
                // neutral mode is applied to the drive motors while disabled.
                final var idle = new SwerveRequest.Idle();
                RobotModeTriggers.disabled().whileTrue(
                                drivetrainSubsystem.applyRequest(() -> idle).ignoringDisable(true));

                joystick.a().whileTrue(drivetrainSubsystem.applyRequest(() -> brake));
                joystick.b().whileTrue(drivetrainSubsystem.applyRequest(
                                () -> point.withModuleDirection(
                                                new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))));

                // Run SysId routines when holding back/start and X/Y.

                // Reset the field-centric heading on left bumper press.
                joystick.pov(180)
                                .onTrue(drivetrainSubsystem
                                                .runOnce(() -> drivetrainSubsystem.resetRotation(new Rotation2d(0))));

                drivetrainSubsystem.registerTelemetry(logger::telemeterize);
                joystick.x().onTrue(intakeSubsystem.intakeDown());
                joystick.pov(270).onTrue(intakeSubsystem.intakeMiddle());
                joystick.pov(0).onTrue(shooterSubsystem.shootOut());
                joystick.pov(90).onTrue(shooterSubsystem.stopShooting());
        }

        public Command getAutonomousCommand() {
                // return new SequentialCommandGroup(drivetrainSubsystem.applyRequest(()->
                // drive.withVelocityX(4)).withTimeout(1)).withTimeout(1).andThen(drivetrainSubsystem.applyRequest(()->drive.withVelocityY(-5)).withTimeout(2));
                // return Commands.repeatingSequence(new FunctionalCommand(
                // ()-> autoSubsystem.getSpeeds(),
                // ()->drivetrainSubsystem.applyRequest(()->drive.withVelocityX(autoSubsystem.PickAutoToRun().vxMetersPerSecond)),
                // Trigger ->{}, ()->autoSubsystem.checking(),
                // drivetrainSubsystem,autoSubsystem));
                // return
                // Commands.repeatingSequence(autoSubsystem.PickAutoToRun()).unless(()->autoSubsystem.checking()
                // ==true);
               return AutoBuilder.buildAuto(chooser.getSelected());
               
        }

}
