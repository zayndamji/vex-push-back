# vex-push-back

Code for 11101B's robot in the 2025-26 VEX V5 Robotics Competition season, built with PROS.

This contains the code we ran at VEX Worlds 2026, including our own library, `barc`, a scorer controller for the intake, arm and PTO, the match and skills autons, and a selector on the brain screen for alliance color, side and auton type.

`barc` tracks position with odometry from tracking wheels or the drivetrain and an IMU. Its movements are `moveToPose`, `moveToPoint`, `turnToHeading`, `turnToPoint`, `swingToHeading` and `moveDistance`. Each one runs on PID with exit conditions and picks its gains by how far it has to go. The movement code is built on top of [LemLib](https://github.com/LemLib/LemLib). Distance sensors can reset the robot's position against the field walls.

The `Scorer` class runs the intake, arm and PTO.

## Layout

| Path | What it holds |
|---|---|
| `src/main.cpp` | Initialize, autonomous and driver control |
| `src/config.cpp` | Ports, chassis, odometry and PID constants |
| `src/selector.cpp` | Auton selector on the brain screen |
| `src/autons/` | Match autons in `match/`, and skills in `skills.cpp` |
| `src/barc/`, `include/barc/` | The `barc` library, including movement algorithms, distance sensor resets, scorer control, and utilities |
| `record/` | Script that records an auton run and posts it to Slack |
| `firmware/`, `include/pros/`, `include/liblvgl/` | PROS kernel 4.2.2 and LVGL 9.2.0 |

## Build

Needs the PROS CLI or the PROS extension for VS Code.

```bash
pros make
pros upload
```

## Recording runs

`record/record.js` opens a PROS terminal and starts a Camo Studio recording when the auton starts. It stops the recording when the brain prints the auton's duration, then posts the video and the terminal log to Slack. It only runs on macOS.

```bash
npm install --prefix record
cp .env.example .env    # then fill in the values
node record/record.js
```

| Variable | What it is |
|---|---|
| `SLACK_TOKEN` | Slack bot token with the `files:write` scope |
| `SLACK_CHANNEL_ID` | Channel the run is posted to |
| `RECORDINGS_DIR` | Folder Camo Studio saves recordings to |
