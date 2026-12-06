# Team 14607 Robot Uprising: Checkmate (2026-27 BIOBUZZ)

Same layout as last year (25-26RC): the robot class owns the hardware, mechanisms own their own logic,
OpModes only read gamepads and call methods.

```
robots/        the robot itself
  RobotBase      hub, IMU, battery voltage, small helpers
  MecanumDrive   the four drive motors
  DriveBot       drivetrain-only robot (for drive testing)
  CheckmateBot   THE robot: drivetrain + intake + catapult. Every OpMode makes one of these.

mechanisms/    one class per mechanism, each a state machine with update() called every loop
  Catapult       home / hold / fire / return; loads its tuned numbers from the Control Hub

autos/         one file per starting spot (all real logic is in AllianceAutoBase)
  AllianceAutoBase       the auto: paths, shots, pickups, park. Written for red, mirrored for blue.
  RedAllianceUpAuto / RedAllianceDownAuto / BlueAllianceUpAuto / BlueAllianceDownAuto
  NoFlowerAutoBase       the same 4 starts without FLOWER pickups (preload + GARDEN only)
  Red/Blue Alliance Up/Down NoFlowerAuto

teleops/
  MainTeleOp     the competition TeleOp (opens automatically after any auto)
  tuning/        "Tune: ..." OpModes: CatapultAutoTuner, PedroPathCheck
  test/          Motor Direction Test, Robot Test (pit checks)

pedro/         Pedro Pathing setup
  Constants      drivetrain, odometry and follower numbers (from the Pedro tuners)
  Tuning + procedures/   Pedro's own tuners (Mecanum, Pinpoint, Foresight, Tests)

util/
  drive/         rate limiters that stop the robot jerking / tipping
  logging/       CsvLogger for tuner data
```

Docs (tuning steps, auto plan, change log) are in `docs/` at the repo root; math scripts in `tools/`.

**Rule:** only `mechanisms/Catapult` sets catapult power in competition code. Constants that a person
tunes are `public static` with a comment saying what changing them does.
