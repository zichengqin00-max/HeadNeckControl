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
