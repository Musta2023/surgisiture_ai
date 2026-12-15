# SurgiSuture full camera pipeline on Jetson

This is the DGX public pipeline adapted to a camera connected to the Jetson. It includes the wound model and entry/exit points, C4 needle model and needle center, and existing thread detector. It does not connect to the DGX or issue robot commands.

A background run is currently active. The preview listens only on Jetson localhost. From another computer, open a terminal on that computer and keep this SSH tunnel open:

```bash
ssh -L 8766:127.0.0.1:8766 team@172.16.10.115
```

Open http://127.0.0.1:8766 on that computer. The results include `pairs` (entry/exit points) and `needle_center`; pixel origin is the top-left corner. The camera frame is reduced to a maximum of 512 pixels along its longest edge, matching the public pipeline. Coordinates refer to this processed frame, whose dimensions appear in the result.

Check and stop the background run on the Jetson:

```bash
systemctl --user status surgisuture-full-camera
systemctl --user stop surgisuture-full-camera
```

The background service is transient; it will not start automatically after reboot. To run manually, first stop any existing camera run, then:

```bash
cd ~/surgisuture_ws/model
./run_camera.sh
```

Use `--camera /dev/video0` to specify a camera, `--display` on a graphical desktop, or `--max-frames 3` for a short test. CUDA uses bfloat16 by default to fit Jetson memory. PyTorch reports that this Orin architecture is not officially supported by its installed build; inference has been tested with the connected camera, but longer-term stability has not been established. The preview contains candidate 2D detections, not robot-ready physical coordinates.
