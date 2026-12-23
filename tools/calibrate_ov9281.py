#!/usr/bin/env python3
"""Calibrate the OV9281 hive camera on a laptop with a checkerboard shown on a screen (no printer).

Opens the camera as a USB webcam at 640x480 MJPEG (the mode the robot uses), shows the live view, finds the
checkerboard, and collects frames: SPACE grabs the current frame when the corners are found, A toggles auto-grab
(grabs whenever the board has moved enough since the last grab). Q or ENTER runs cv2.calibrateCamera once at least
--min-frames frames are collected and prints fx, fy, cx, cy, the RMS reprojection error and the Java lines to paste
into HiveCamera. ESC quits without calibrating.

    pip install opencv-python
    python tools/calibrate_ov9281.py --cols 9 --rows 6 --square-mm 25 --camera 0

--cols/--rows count INNER corners (where four squares meet), not squares: a board of 10 x 7 squares is 9 x 6.
See tools/README-calibration.md.
"""

import argparse
import sys
import time

import cv2
import numpy as np


def parse_args():
    p = argparse.ArgumentParser(description="OV9281 checkerboard calibration (640x480 MJPEG)")
    p.add_argument("--cols", type=int, default=9, help="inner corners across (default 9)")
    p.add_argument("--rows", type=int, default=6, help="inner corners down (default 6)")
    p.add_argument("--square-mm", type=float, default=25.0,
                   help="side of one square as shown on the screen, mm (only scales the board; fx/fy do not depend"
                        " on it)")
    p.add_argument("--camera", type=int, default=0, help="camera index (default 0)")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--min-frames", type=int, default=15, help="frames needed before calibrating (default 15)")
    p.add_argument("--auto", action="store_true", help="start with auto-grab on")
    p.add_argument("--move-px", type=float, default=40.0,
                   help="auto-grab: mean corner movement since the last grab, pixels (default 40)")
    return p.parse_args()


def fourcc_text(value):
    v = int(value)
    return "".join(chr((v >> (8 * i)) & 0xFF) for i in range(4))


def open_camera(index, width, height):
    backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        sys.exit("Could not open camera %d. Try another --camera index, and close any other app using it." % index)
    # FOURCC first: the OV9281 offers 640x480 only as MJPEG (YUY2 is 1280x800/720).
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    ok, frame = cap.read()
    if not ok or frame is None:
        sys.exit("Camera opened but gave no frame.")
    got_w = frame.shape[1]
    got_h = frame.shape[0]
    print("Camera %d: %dx%d, FOURCC %s (asked %dx%d MJPG)"
          % (index, got_w, got_h, fourcc_text(cap.get(cv2.CAP_PROP_FOURCC)), width, height))
    if (got_w, got_h) != (width, height):
        print("WARNING: the camera did not give %dx%d. The robot runs 640x480 MJPEG; intrinsics from another size"
              " do not apply there." % (width, height))
    return cap, (got_w, got_h)


def board_points(cols, rows, square_mm):
    obj = np.zeros((rows * cols, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_mm
    return obj


def find_corners(gray, cols, rows):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    found, corners = cv2.findChessboardCorners(gray, (cols, rows), flags)
    if not found:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)


def calibrate(object_points, image_points, size):
    print("\nCalibrating with %d frames..." % len(image_points))
    rms, k, dist, _, _ = cv2.calibrateCamera(object_points, image_points, size, None, None)
    # The SDK's setLensIntrinsics takes fx, fy, cx, cy only (no distortion terms), so also fit with distortion held
    # at zero: those numbers match what the robot can actually use.
    zero_flags = (cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
    rms0, k0, _, _, _ = cv2.calibrateCamera(object_points, image_points, size, None, np.zeros(5), flags=zero_flags)

    print("\nWith lens distortion (best fit):")
    print("  fx %.2f  fy %.2f  cx %.2f  cy %.2f   RMS %.3f px" % (k[0, 0], k[1, 1], k[0, 2], k[1, 2], rms))
    print("  distortion k1 k2 p1 p2 k3: %s" % " ".join("%.4f" % d for d in dist.ravel()))
    print("Distortion held at zero (what the SDK can use):")
    print("  fx %.2f  fy %.2f  cx %.2f  cy %.2f   RMS %.3f px" % (k0[0, 0], k0[1, 1], k0[0, 2], k0[1, 2], rms0))
    if rms > 1.0:
        print("RMS above 1 px: retake with sharper frames, more angles and the board filling more of the image.")

    print("\nPaste into HiveCamera.java (distortion-free fit; the SDK ignores distortion):\n")
    print("    public static double FX = %.2f;" % k0[0, 0])
    print("    public static double FY = %.2f;" % k0[1, 1])
    print("    public static double CX = %.2f;" % k0[0, 2])
    print("    public static double CY = %.2f;" % k0[1, 2])
    print("\nValid only for %dx%d and this focus. Do not refocus the lens after calibrating." % size)


def main():
    args = parse_args()
    cap, size = open_camera(args.camera, args.width, args.height)
    obj = board_points(args.cols, args.rows, args.square_mm)
    object_points = []
    image_points = []
    last_grab = None
    auto = args.auto
    flash_until = 0.0
    window = "OV9281 calibration"
    print("SPACE grab | A auto-grab on/off | Q or ENTER calibrate | ESC quit")

    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            print("Frame read failed.")
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners = find_corners(gray, args.cols, args.rows)
        view = frame.copy() if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        if corners is not None:
            cv2.drawChessboardCorners(view, (args.cols, args.rows), corners, True)

        moved = corners is not None and (
            last_grab is None or float(np.mean(np.linalg.norm(corners - last_grab, axis=2))) > args.move_px)
        key = cv2.waitKey(1) & 0xFF
        grab = corners is not None and ((key == ord(" ")) or (auto and moved))
        if key == ord(" ") and corners is None:
            print("No board found in this frame.")
        if grab:
            object_points.append(obj.copy())
            image_points.append(corners)
            last_grab = corners
            flash_until = time.time() + 0.15
            print("Grabbed %d" % len(image_points))

        status = "%d / %d frames   board %s   auto %s" % (
            len(image_points), args.min_frames, "FOUND" if corners is not None else "not found",
            "ON" if auto else "off")
        color = (0, 200, 0) if corners is not None else (0, 0, 255)
        cv2.putText(view, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        cv2.putText(view, "SPACE grab  A auto  Q/ENTER calibrate  ESC quit", (10, view.shape[0] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        if time.time() < flash_until:
            view = cv2.bitwise_not(view)
        cv2.imshow(window, view)

        if key in (ord("a"), ord("A")):
            auto = not auto
        elif key == 27:
            print("Quit without calibrating.")
            break
        elif key in (ord("q"), ord("Q"), 13, 10):
            if len(image_points) < args.min_frames:
                print("Need at least %d frames, have %d." % (args.min_frames, len(image_points)))
                continue
            cap.release()
            cv2.destroyAllWindows()
            calibrate(object_points, image_points, size)
            return

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
