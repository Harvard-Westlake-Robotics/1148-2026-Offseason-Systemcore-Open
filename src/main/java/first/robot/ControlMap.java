package first.robot;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.funnel.Funnel;
import first.robot.subsystems.funnel.FunnelConstants;
import first.robot.subsystems.intake.Intake;
import first.robot.subsystems.intake.IntakeConstants;
import first.robot.subsystems.wrist.IntakeWrist;
import first.robot.subsystems.wrist.WristConstants;

import org.wpilib.command2.Commands;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.command2.button.CommandNiDsPS5Controller;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class ControlMap {
    private static ControlMap instance;

    public static ControlMap getInstance() {
        if (instance == null) {
            instance = new ControlMap();
        }
        return instance;
    }

    private ControlMap() {
    }

    public void configurePreset1(CommandNiDsXboxController operator, CommandNiDsPS5Controller driver) {
        // -------- DRIVER CONTROLS ---------

        // Reset robot pose rotation to 0°
        driver
                .getHID().povUp().multiPress(2, 1)
                .onTrue(
                        Commands.runOnce(
                                () -> Drive.getInstance()
                                        .setPose(
                                                new Pose2d(
                                                        Drive.getInstance()
                                                                .getPose()
                                                                .getTranslation(),
                                                        MatchState.getAlliance()
                                                                .orElse(Alliance.BLUE) == Alliance.BLUE
                                                                        ? new Rotation2d()
                                                                        : new Rotation2d(
                                                                                Math.PI))),
                                Drive.getInstance())
                                .ignoringDisable(true));

        // Intake Controls

        // Hold wrist up without intake (and run intake when bringing wrist up for
        // shooting)
        // To prevent balls from getting stuck on the intake, this version only brings
        // the wrist up slightly, even when shooting
        driver.L1()
                .onTrue(
                        Commands.either(
                                Commands.runOnce(() -> {
                                    Intake.getInstance().runVoltage(IntakeConstants.fastIntakeVoltage);
                                    IntakeWrist.getInstance().goToPosition(WristConstants.slightlyUpPositionRotations);
                                }, IntakeWrist.getInstance(), Intake.getInstance()),
                                Commands.runOnce(() -> {
                                    IntakeWrist.getInstance().goToPosition(WristConstants.slightlyUpPositionRotations);
                                }, IntakeWrist.getInstance()),
                                () -> RobotContainer.shooterCommand.isRunningFunnel()))
                .onFalse(Commands.runOnce(() -> {
                    Intake.getInstance().runVoltage(0);
                    IntakeWrist.getInstance().goToPosition(WristConstants.deployedPositionRotations);
                    IntakeWrist.getInstance().isDown = true;
                }, IntakeWrist.getInstance(), Intake.getInstance()));

        // Hold wrist up without intake (and run intake when bringing wrist up for
        // shooting)
        // Original version (brings the wrist up fully)
        driver.getHID().povLeft()
                .onTrue(
                        Commands.either(
                                Commands.runOnce(
                                        () -> {
                                            IntakeWrist.getInstance()
                                                    .runVoltage(WristConstants.shootingVoltage);
                                            IntakeWrist.getInstance().isDown = false;
                                            Intake.getInstance().runVoltage(
                                                    IntakeConstants.fastIntakeVoltage);
                                        },
                                        IntakeWrist.getInstance(), Intake.getInstance()),
                                Commands.runOnce(
                                        () -> {
                                            IntakeWrist.getInstance()
                                                    .goToPosition(WristConstants.stowedPositionRotations);
                                            IntakeWrist.getInstance().isDown = false;
                                        },
                                        IntakeWrist.getInstance()),

                                () -> RobotContainer.shooterCommand.isRunningFunnel()))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    IntakeWrist.getInstance()
                                            .goToPosition(WristConstants.deployedPositionRotations);
                                    IntakeWrist.getInstance().isDown = true;
                                },
                                IntakeWrist.getInstance()));

        // Run intake (hold)
        // Also applies voltage downward to the wrist if it is down, so it doesn't
        // bounce when intaking
        driver.L2().onTrue(Commands.runOnce(() -> {
            Intake.getInstance().runVoltage(12);
            if (IntakeWrist.getInstance().isDown) {
                IntakeWrist.getInstance().runVoltage(WristConstants.intakeDeployVoltage);
            }
        }, Intake.getInstance(), IntakeWrist.getInstance())).onFalse(Commands.runOnce(() -> {
            Intake.getInstance().runVoltage(0);
            if (IntakeWrist.getInstance().isDown) {
                IntakeWrist.getInstance().runVoltage(0);
            }
        }, Intake.getInstance(), IntakeWrist.getInstance()));

        // Run outtake (hold)
        // There is a known issue with this control where the funnel won't actually
        // outtake due to ShooterCommand stopping it (didn't fix due to time
        // constraints)
        operator.leftTrigger().onTrue(Commands.runOnce(() -> {
            Intake.getInstance().runVoltage(IntakeConstants.reverseIntakeVoltage);
            Funnel.getInstance().runVoltageFunnel(-12);
            Funnel.getInstance().runVoltageIndexer(-12);
        }, Intake.getInstance(), Funnel.getInstance())).onFalse(Commands.runOnce(() -> {
            Intake.getInstance().runVoltage(0);
            Funnel.getInstance().runVoltageFunnel(FunnelConstants.funnelSlowVolts);
            Funnel.getInstance().runVoltageIndexer(FunnelConstants.indexerSlowVolts);
            if (IntakeWrist.getInstance().isDown) {
                IntakeWrist.getInstance().runVoltage(0);
            }
        }, Intake.getInstance(), Funnel.getInstance()));

        // Funnel Controls

        // Run funnel (hold)
        driver
                .R1()
                .whileTrue(
                        Commands.run(
                                () -> {
                                    RobotContainer.shooterCommand.runFunnel();
                                })
                                .until(() -> RobotContainer.shooterCommand.runningFunnel))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.stopFunnel();
                                }));

        // Shooting Controls

        // Autorotate (hold)
        driver
                .R2()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand
                                            .setAutoRotating(true);
                                }))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand
                                            .setAutoRotating(false);
                                }));

        // Current Shifting
        // We were originally testing out a system where our driver controller
        // (temporarily swapped with the operator controller so it was an Xbox) had the
        // backpaddles map to different supply current limits for our drivebase, so we
        // could get higher torque and acceleration temporarily during a match
        // After testing, we found that it didn't make a noticeable difference, so we
        // didn't end up using it

        // driver.faceUp().onTrue(Commands.runOnce(() -> {
        // Drive.getInstance().changeCurrentLimitsAndNeutralMode(DriveConstants.kSlipCurrent.in(Amps),
        // 60, 40, 5.0,
        // NeutralModeValue.Brake);
        // }, Drive.getInstance())).onFalse(Commands.runOnce(() -> {
        // Drive.getInstance().changeCurrentLimitsAndNeutralMode(DriveConstants.kSlipCurrent.in(Amps),
        // 40, 40, 0.0,
        // NeutralModeValue.Brake);
        // }, Drive.getInstance()));

        // driver.faceDown().onTrue(Commands.runOnce(() -> {
        // Drive.getInstance().changeCurrentLimitsAndNeutralMode(DriveConstants.kSlipCurrent.in(Amps),
        // 80, 40, 2.0,
        // NeutralModeValue.Brake);
        // }, Drive.getInstance())).onFalse(Commands.runOnce(() -> {
        // Drive.getInstance().changeCurrentLimitsAndNeutralMode(DriveConstants.kSlipCurrent.in(Amps),
        // 40, 40, 0.0,
        // NeutralModeValue.Brake);
        // }, Drive.getInstance()));

        // --------------- OPERATOR CONTROLS ---------------

        // Set wrist to deployed position for if it was down when we started the robot
        operator
                .getHID().povRight()
                .multiPress(2, 1)
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    IntakeWrist.getInstance().resetPosition(
                                            WristConstants.deployedPositionRotations);
                                },
                                IntakeWrist.getInstance()));

        // X-Lock
        // When any non-zero control inputs are given, this will be overridden
        operator
                .rightTrigger()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    Drive.getInstance().stopWithX();
                                },
                                Drive.getInstance()));

        // Shooter Controls

        // Autoaim (hold)
        operator
                .rightBumper()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand
                                            .setAutoShooting(true);
                                }))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.reset();
                                }));

        // Aim near preset (hold)
        operator
                .y()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.shootNear();
                                }))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.reset();
                                }));

        // Aim middle preset (hold)
        operator
                .x()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.shootMiddle();
                                }))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.reset();
                                }));

        // Aim tower preset (hold)
        operator
                .a()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.shootTower();
                                }))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.reset();
                                }));

        // Aim trench preset(hold)
        operator
                .b()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.shootTrench();
                                }))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.reset();
                                }));

        // Aim near pass preset (hold)
        operator
                .getHID().povLeft()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.nearPass();
                                }))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.reset();
                                }));

        // Aim far pass preset (hold)
        operator
                .getHID().povDown()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.farPass();
                                }))
                .onFalse(
                        Commands.runOnce(
                                () -> {
                                    RobotContainer.shooterCommand.reset();
                                }));

        // Put wrist slightly up (hold)
        operator
                .leftBumper()
                .onTrue(Commands.runOnce(() -> {
                    IntakeWrist.getInstance().goToPosition(WristConstants.slightlyUpPositionRotations);

                }, IntakeWrist.getInstance()))
                .onFalse(Commands.runOnce(() -> {
                    IntakeWrist.getInstance().goToPosition(WristConstants.deployedPositionRotations);
                    IntakeWrist.getInstance().isDown = true;
                }, IntakeWrist.getInstance()));

        // Deploy wrist with a lot of voltage to unjam hopper
        operator.getHID().povUp().onTrue(Commands.runOnce(() -> {
            IntakeWrist.getInstance().runVoltage(WristConstants.firstDeployVoltage);
            IntakeWrist.getInstance().isDown = true;
        }, IntakeWrist.getInstance())).onFalse(Commands.runOnce(() -> {
            IntakeWrist.getInstance().goToPosition(WristConstants.deployedPositionRotations);
        }, IntakeWrist.getInstance()));
    }
}
