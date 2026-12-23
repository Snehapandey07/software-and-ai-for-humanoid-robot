# Humanoid robot: Step 1 joint control

Dec 22, 2026 · @Sneha

## Why we did this step

Every robot feature ends in moving a joint, so joint control comes
first. A wave, a greeting and face following will all use the same
function, `set_joint()`.

-   It can be built and tested in simulation, without the PCB, firmware
    or a finished robot.
-   Mistakes on screen cannot damage servos or printed parts.
-   The real robot can be connected later without rewriting the features
    above this function.

## What we did

We wrote one Python script, `robot_joints.py`, that controls every
movable joint of the robot model in PyBullet.

  -------------------------------------------------------------------------
  Part of the script  What it does
  ------------------- -----------------------------------------------------
  Model loading       Finds the URDF, fixes the mesh file paths and fixes
                      the robot's base

  Joint list          Reads all movable joints and hides the sensor gears

  `joints.json`       Stores each joint's lower and upper limit in radians

  `set_joint()`       Moves one joint and keeps the angle within its limits

  Sliders             Move each joint by hand

  Test all joints     Wiggles joints one by one to identify them
  button              

  `send_to_esp32()`   Prints the command; nothing goes to hardware
  -------------------------------------------------------------------------

Status on 22 December 2026: the code passes a syntax check, and its
logic was tested with a stand-in for PyBullet. It has not yet been run
with real PyBullet or our URDF.

To run it: install PyBullet (`pip install pybullet`), put the script
with the URDF and meshes, then run `python robot_joints.py`. Joints
without a URDF limit get a temporary ±1.57 rad (±90°).

## Changes needed for the real robot

The `set_joint()` name can stay, but the current script must not drive
real servos as it is. It moves simulated joints instantly, and its
limits are partly guesses.

  --------------------------------------------------------------------------------
  Area            Now (simulation)         Change at integration
  --------------- ------------------------ ---------------------------------------
  Communication   Prints the command       Send it to the ESP32 over USB serial
                                           (`pyserial`) and confirm receipt

  Firmware        None                     Receive commands and drive servos
                                           through the PCA9685

  Joint mapping   Joint names only         Map each name to a driver board and
                                           channel; 21 servos need two 16-channel
                                           boards

  Calibration     URDF angles              Set each servo's zero, direction and
                                           pulse range

  Limits          Some are ±1.57 rad       Measure safe limits on each joint and
                  guesses                  enforce them in firmware too

  Speed           Joint jumps to the angle Move in small timed steps at a limited
                                           speed

  Start-up        Sliders start at 0       Read the actual position first, then
                                           move slowly to a safe pose

  Feedback        None                     Read the position sensors and stop if a
                                           joint does not follow

  Test all joints Moves about 0.5 rad and  Write a separate slow hardware test
                  sends nothing to the     with small movements, one joint at a
                  ESP32                    time

  Safety          Not needed               Add an emergency stop that cuts servo
                                           power, and a timeout if messages stop

  Power           Not needed               Use a separate high-current servo
                                           supply with a common ground
  --------------------------------------------------------------------------------

Before the first hardware test:

-   [ ] Agree on the message format, joint IDs and units
-   [ ] Decide who writes the ESP32 firmware
-   [ ] Check the servo models on their labels and choose the power
    supply
-   [ ] Test one unloaded servo before connecting any joint
