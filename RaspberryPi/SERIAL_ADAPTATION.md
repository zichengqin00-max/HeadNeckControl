# Stage 5: serial-control preview

From the repository root, with the `headneck` environment active:

```
python RaspberryPi/main_serial.py --pose 10 0 0 --seconds 2
python RaspberryPi/main_serial.py --anim RaspberryPi/anim_data/neck.anim
python RaspberryPi/main_serial.py --arkit --bind 127.0.0.1 --port 9003
```

The new entry point uses upstream HeadMapper and its JSON matrix. It replaces
PWM execution with old-space angles -> new physical positions -> synchronized
rate-limited targets -> 41-byte frames. This is software preview, not a physical
simulation; frames are printed, never sent. No serial port is opened. The old
entry point is unchanged for reference. No Adafruit packages are required for
the new entry point. `--mapping` accepts an explicit mapping JSON in the stage 4
schema. Without it, a hypothetical identity ordering, positive direction and
0.1 scale are used only for preview. Never treat that mapping as calibration.
The output cadence is nominal 50 Hz, not real-time guaranteed. --pose uses
upstream XYZ axes, not verified physical pitch/yaw/roll labels. The original
animation file is played once. ARKit uses the original packet layout; stale
input stops preview ticks. The controller accepts legacy full-angle vectors,
dictionaries, or indexed pairs; a new target replaces the previous one.

Hardware enable remains intentionally unavailable: the full tendon safe
workspace, channel correspondence, direction and travel scale still require
confirmation. Device readiness, mode acknowledgements and motion supervision
must be integrated before enabling physical writes. No calibration or Flash
writes are performed. Stopping preview is not an emergency stop.

## Stage 6: guarded hardware path

`main_serial.py` remains offline. `main_live.py` is a separate, explicitly
confirmed static XYZ target entry point. It reads eight board parameters and
the calibration flag, verifies board zero and velocity limits, requests debug
mode and waits for its acknowledgement and subsequent status before moving.
The first software target starts from measured positions, not from zero.
`LiveMotion` is the single-owner backend intended for future GUI/animation
integration; it polls feedback before sending each coordinated command.

Copy the two templates to local files only after obtaining verified data for
this assembly. Fill in the actual channel ordering, direction, scale, old
zero, confirmed combined pose workspace, safe travel, tracking error, load
and temperature thresholds, and previously validated gains. The template
intentionally refuses operation; never just change its confirmation boolean.
The stage caps software speed at 2 deg/s for initial integration. A rectangular
XYZ bound and per-servo range alone do not guarantee safe tendon tension.

After hardware prerequisites are confirmed, the entry point syntax is:

```
python RaspberryPi/main_live.py --hardware --mapping servo_mapping.json \
  --profile live_profile.json --pose X Y Z --seconds 2
```

Use actual numeric XYZ values in the confirmed workspace. No calibration flag
clear, zero write, or Flash write is sent. Normal timed completion explicitly
requests mode exit. Faults or Ctrl+C cancel future motion and close the port;
they do not command torque-off or cut power. Board behavior after loss of host
frames, actual feedback cadence and physical safety are not verified by mocks.
Use the existing hardware power cutoff and support the load. Do not run the
old HeadTool simultaneously. This stage adds no live ARKit or animation entry;
those and the graphical UI remain to be connected in the next stage.
