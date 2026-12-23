# OV9281 hive camera calibration (no printer)

The AprilTag pose (range, height, tilt) is only as good as the lens numbers FX, FY, CX, CY in
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/vision/HiveCamera.java`. The code starts from a guess
(FX = FY = 500, CX = 320, CY = 240). Two ways to do better:

1. **Laptop script (best):** `tools/calibrate_ov9281.py` with a checkerboard shown on a screen. Gives all four numbers.
2. **On the robot (quick):** the Hive Camera Test's distance helper. Corrects FX/FY only (see the end).

## 1. Set up

- Python 3 and OpenCV: `pip install opencv-python`
- Unplug the OV9281 from the Control Hub and plug it into the laptop by USB.
- Do not refocus the lens, now or after. Calibration is only valid for the focus it was taken at.

## 2. Show a checkerboard on a screen

Use a second screen, a tablet or a phone so the camera can be moved around it (or move the screen in front of the
camera).

- Make a board image: search "checkerboard generator" (for example calib.io's pattern generator) and pick a
  **10 x 7 squares** board, or draw one in any drawing app. Black and white squares, all the same size, with a white
  margin around the board.
- Open it **full screen** with no zoom smoothing (an image viewer at 100% or "fit to screen" is fine) and turn the
  screen brightness up. Turn off night-light / blue-light filters and auto-brightness.
- The script counts **inner corners** (where four squares meet): a 10 x 7 squares board is `--cols 9 --rows 6`.

### Measure a square on the screen

Put a ruler on the screen and measure across several squares, then divide (for example 5 squares = 127 mm gives
25.4 mm). Pass it as `--square-mm`. It only sets the board's scale: fx, fy, cx, cy do not depend on it, so a rough
number is fine. Measure again if you change the zoom or move the image to another screen.

## 3. Run

```
python tools/calibrate_ov9281.py --cols 9 --rows 6 --square-mm 25 --camera 0
```

- It opens the camera at **640x480 MJPEG**, the mode the robot uses, and prints what it actually got. If it says a
  different size or FOURCC, the numbers will not match the robot. Try another `--camera` index (the laptop's own
  webcam is often 0).
- Coloured corner marks mean the board is found.
- **SPACE** grabs the frame (only when the board is found). **A** toggles auto-grab: it grabs whenever the board has
  moved far enough since the last grab.
- Collect **at least 15** frames, 20 to 30 is better. **Q** or **ENTER** calibrates; **ESC** quits.

### Tips for good frames

- **Angles:** tilt the board up to about 45 degrees left, right, up and down. Flat-on frames alone cannot separate
  focal length from distance.
- **Corners of the image:** put the board near every edge and corner of the picture, not only the middle. Fill a good
  part of the image in some frames, and use some further away.
- **Sharp:** hold still for each grab. Blurry or moiré frames (stripes from the screen pixels) hurt; move slightly
  closer or further if you see stripes. Avoid reflections of lamps on the screen.
- RMS error under about 0.5 px is good; over 1 px means retake.

## 4. Use the result

The script prints, for example:

```
    public static double FX = 512.34;
    public static double FY = 511.80;
    public static double CX = 318.20;
    public static double CY = 243.10;
```

Paste these over the defaults in `HiveCamera.java`. They are the **distortion-free** fit: the SDK's
`setLensIntrinsics` takes no distortion terms, so the script fits with distortion held at zero for the numbers to
paste, and also prints the full fit with distortion for reference. Put the camera back on the robot without touching
the focus.

## On the robot: Hive Camera Test distance helper (FX/FY only)

1. Run **Hive Camera Test**. Put one hive cluster near the **middle** of the image.
2. Tape-measure from the lens to the **middle of the cluster's row of four tags**. Set
   `HiveCameraTest.CAL_DISTANCE_IN` in Panels to that number (default 36).
3. Telemetry shows each cluster's range and "suggested FX/FY". Press **gamepad 1 X**: FX and FY are scaled by
   `CAL_DISTANCE_IN / range` and the camera reopens with them. Pressing X again works from the new values, so it
   does not compound.
4. Copy the new FX/FY into `HiveCamera.java`: Panels values are lost when the Robot Controller app restarts.

This fixes the focal length only (CX, CY stay at the guess) and assumes the cluster is near the image middle; the
laptop script is more accurate.
