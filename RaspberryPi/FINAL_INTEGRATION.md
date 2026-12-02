# Stages 8–10: combined motion integration

Apply after stage 7. No calibration or Flash writes. Original RBF preserved.

## 1. Offline startup

```sh
python -m pip install -r RaspberryPi/requirements-gui.txt
python RaspberryPi/main_gui.py
```

The default startup never opens a serial port. Direct eight-servo edits are
preview-only (independent cable motion is not necessarily safe).

## 2. Hardware configuration

```sh
python RaspberryPi/configure_motion.py draft
```

This creates `controller/servo_mapping.json` and `controller/live_profile.json`
under RaspberryPi, provided neither already exists. It prints the original RBF
neutral for each source channel; use it as a reference only. For every physical
channel S1–S8, fill the old source channel (a permutation of 1–8), its old zero,
actual direction (+1 or -1) and positive scale (new motor degrees per old motor
degree, based on spool/lever geometry and cable routing). New zero and local
limits already reside in servo_limits.json. A 360-degree motor does not imply
scale=2. The original RBF weights are not re-trained or assumed safe on this rig.

The live profile needs confirmed XYZ bounds and physical neutral offset, load,
temperature, tracking-error limits, and gains. Do not enable the confirmation
flag until the assembled mechanism and the complete intended workspace have
been confirmed with a supported load, independent power cutoff and firmware
behavior understood. Numerical bounds do not establish safe cable tension.

```sh
python RaspberryPi/configure_motion.py check
python RaspberryPi/configure_motion.py check --anim RaspberryPi/anim_data/neck.anim
```

These are offline numerical checks, not a hardware validation. The first checks
neutral and six axis endpoints; the second checks all file samples as well.
Mixed-axis trajectories and intervening interpolated steps need physical review.

## 3. GUI runtime

- Close HeadTool and other serial clients before opening the new GUI.
- Read-only monitor first: it opens the serial port, polls status, no commands.
- With reviewed config files, use live initialization (read queries), then the
  explicit arm control. Actual servo positions initialize the motion state.
- Start with a small, slow XYZ target within the confirmed envelope. Verify
  direction, coupling, load and hardware stop before progressing. Do not skip
  this final physical commissioning; the software has no tension sensor model.
- GUI sliders, one-cycle waves, animation files and ARKit use the same guarded
  XYZ target path, 41-byte TX frame and 149-byte feedback decode.
- Each live automatic source requires separate operator confirmation. Wave and
  animation end, source errors, or ARKit loss (>0.5s) cancel the host session;
  they do NOT guarantee torque-off, controlled deceleration, or a safe pose.
- ARKit live mode requires an explicit sender IPv4 and bind address. IP filtering
  is not authentication; use an isolated trusted LAN only. Never expose UDP to
  untrusted networks. Pose bounds are checked before the mapper can clamp them.
- The original coordinate labels remain XYZ until physical axis correspondence
  is confirmed. Wave/animation speed may lag the intended trajectory because
  the live controller limits motor speed to 2 degrees/s or less; do not raise
  speed or gains to compensate without mechanical review.
- Stop host transmission or disconnect does not equal physical emergency stop.
  On fault, no automatic restart or return to neutral. Hardware cutoff required.

No physical hardware was connected in the development environment. The final
motion result cannot be claimed until commissioning of the actual neck.
