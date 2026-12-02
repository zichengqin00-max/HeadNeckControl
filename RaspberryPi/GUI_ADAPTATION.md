# HeadNeckControl Ubuntu GUI (stage 7)

Apply stages 1–6 first. From the repository root:

```bash
python -m pip install -r RaspberryPi/requirements-gui.txt
python RaspberryPi/main_gui.py
```

The GUI starts offline. The original XYZ RBF mapper is preserved. The default
preview mapping is deliberately hypothetical, never used to enable hardware.
All eight position, Kp and Kd fields in the direct-control tab are preview-only.
Preview frames are 41 bytes; the hex display does not represent actual writes.
XYZ is the original coordinate system, not a confirmed anatomical axis mapping.

## Serial and motion

- Read-only connection opens the port and polls incoming status frames without
  writing commands. It may show no status if the board does not stream feedback.
- Live initialization uses the stage-6 LiveMotion API and queries parameters
  and calibration flag. It requires independent, verified mapping and profile
  files; the existing templates intentionally cannot enable movement.
- After initialization, explicitly confirm arm. This requests the board mode;
  it does not automatically submit a pose. Submit an XYZ pose explicitly or
  enable continuous slider target updates. Disabling continuous updates does
  not cancel the last target. Stop host transmission to cancel future writes.
- Live commands use the profile's per-servo gains, not the preview gain controls.
- All automatic actions, animation and ARKit UDP inputs are preview-only in
  stage 7. ARKit is local-only by default; explicitly supply a LAN bind address
  if required. No arbitrary external UDP source can command hardware here.
- A separate worker owns the serial port; the GUI does not perform blocking
  device queries. A stale GUI heartbeat stops the live session. Device queries
  in progress may take until their timeout to finish on disconnect.
- Stop/close does not guarantee torque-off, physical stop or a safe position.
  Use an independent physical emergency stop. Do not run multiple tools on
  the same board. Use normal mode exit only when its behavior is confirmed.

The existing mapping, workspace, gains, and load limits must be independently
confirmed for this specific assembled tendon mechanism. Do not mark a template
confirmed merely to bypass checks. Software tests are not hardware validation.

For stages 8–10 combined, see [FINAL_INTEGRATION.md](FINAL_INTEGRATION.md); it supersedes the stage-7 automatic-source restrictions.
