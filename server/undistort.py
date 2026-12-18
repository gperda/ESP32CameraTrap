"""
undistort.py — Stereo undistortion/rectification outputs using OpenCV

Usage:
    python3 undistort.py <img1> <img2> <out1> <out2> <out_preview> [<calib_json>] [<legacy_mode>]

Arguments:
    img1        Path to left camera JPEG (cam1)
    img2        Path to right camera JPEG (cam2)
    out1        Path for the rectified cam1 PNG
    out2        Path for the rectified cam2 PNG
    out_preview Path for the side-by-side preview PNG
    calib_json  (optional) Path to calibration.json
    legacy_mode (optional) Ignored legacy argument kept for backward compatibility

Exits with code 0 on success, 1 on failure.
Prints a single JSON line to stdout.
"""

import sys
import json
import os
import numpy as np
import cv2
import yaml

def fail(msg: str) -> None:
    print(json.dumps({"success": False, "error": msg}), flush=True)
    sys.exit(1)

def _build_intrinsics(intrinsics):
    fx, fy, cx, cy = intrinsics
    return np.array(
        [
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def load_camchain(calibration_file):
    with open(calibration_file, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    if "cam0" not in data or "cam1" not in data:
        raise ValueError("Calibration file must contain cam0 and cam1 sections")

    cam0 = data["cam0"]
    cam1 = data["cam1"]

    if "intrinsics" not in cam0 or "distortion_coeffs" not in cam0:
        raise ValueError("cam0 intrinsics/distortion_coeffs are missing")
    if "intrinsics" not in cam1 or "distortion_coeffs" not in cam1:
        raise ValueError("cam1 intrinsics/distortion_coeffs are missing")
    if "T_cn_cnm1" not in cam1:
        raise ValueError("cam1 T_cn_cnm1 is missing")

    K0 = _build_intrinsics(cam0["intrinsics"])
    K1 = _build_intrinsics(cam1["intrinsics"])
    d0 = np.asarray(cam0["distortion_coeffs"], dtype=np.float64).reshape(-1)
    d1 = np.asarray(cam1["distortion_coeffs"], dtype=np.float64).reshape(-1)

    T = np.asarray(cam1["T_cn_cnm1"], dtype=np.float64)
    if T.shape != (4, 4):
        raise ValueError("T_cn_cnm1 must be a 4x4 matrix")

    R_0_to_1 = T[:3, :3]
    T_0_to_1 = T[:3, 3]

    return K0, d0, K1, d1, R_0_to_1, T_0_to_1

def load_calibration(path: str):
    with open(path) as f:
        c = json.load(f)

    required = ("K1", "D1", "K2", "D2", "baseline")
    for key in required:
        if key not in c:
            fail(f"calibration.json missing required key: '{key}'")

    K1 = np.array(c["K1"], dtype=np.float64)
    D1 = np.array(c["D1"], dtype=np.float64)
    K2 = np.array(c["K2"], dtype=np.float64)
    D2 = np.array(c["D2"], dtype=np.float64)
    baseline = float(c["baseline"])

    R = np.array(c["R"], dtype=np.float64) if "R" in c else np.eye(3, dtype=np.float64)
    T = np.array(c["T"], dtype=np.float64) if "T" in c else np.array([baseline, 0.0, 0.0])

    return K1, D1, K2, D2, R, T


def make_undistort_preview(left_bgr, right_bgr):
    """Create side-by-side undistorted preview image for browser display."""
    h = max(left_bgr.shape[0], right_bgr.shape[0])
    w = left_bgr.shape[1] + right_bgr.shape[1]
    out = np.zeros((h, w, 3), dtype=np.uint8)

    out[:left_bgr.shape[0], :left_bgr.shape[1]] = left_bgr
    out[:right_bgr.shape[0], left_bgr.shape[1]:left_bgr.shape[1] + right_bgr.shape[1]] = right_bgr
    split_x = left_bgr.shape[1]
    cv2.line(out, (split_x, 0), (split_x, h - 1), (255, 255, 255), 1)
    return out


def main():
    if len(sys.argv) < 4:
        fail("Usage: undistort.py <img1> <img2> <out1> <out2> <outpath> [<calib_json>]")

    left_path = sys.argv[1]
    right_path = sys.argv[2]
    out1_path = sys.argv[3]
    out2_path = sys.argv[4]
    out_path = sys.argv[5]
    calib_path = sys.argv[6] if len(sys.argv) >= 5 else None

    left_bgr = cv2.imread(left_path)
    right_bgr = cv2.imread(right_path)
    if left_bgr is None:
        fail(f"Could not read cam1 image: {left_path}")
    if right_bgr is None:
        fail(f"Could not read cam2 image: {right_path}")

    h = min(left_bgr.shape[0], right_bgr.shape[0])
    w = min(left_bgr.shape[1], right_bgr.shape[1])
    left_bgr = left_bgr[:h, :w]
    right_bgr = right_bgr[:h, :w]

    image_size = (w, h)
    calibrated = False

    left_out = left_bgr
    right_out = right_bgr

    if calib_path and os.path.isfile(calib_path):
        #K1, D1, K2, D2, R, T = load_calibration(calib_path)
        K1, D1, K2, D2, R, T = load_camchain(calib_path)
        # left_out = np.zeros_like(left_bgr)
        # right_out = np.zeros_like(right_bgr)
        # cv2.undistort(left_bgr, K2, D2, left_out)
        # cv2.undistort(right_bgr, K1, D1, right_out)
        # cv2.imwrite(out1_path, left_out)
        # cv2.imwrite(out2_path, right_out)

        R1, R2, P1_, P2_, Q, _, _ = cv2.stereoRectify(
            K1, D1, K2, D2, image_size, R, T,
            flags=cv2.CALIB_ZERO_DISPARITY,
            alpha=0,
        )
        # Persist rectification matrices so triangulation can reuse them.
        # calib_path_out = os.path.splitext(calib_path)[0] + ".json"
        #write calib to the folder of the script
        script_dir = os.path.dirname(os.path.abspath(__file__))
        calib_path_out = os.path.join(script_dir, "calibration.json")
        try:
            calib_data = {}
        #   with open(calib_path_out) as _f:
        #         _calib_data = json.load(_f)
        #         _calib_data["R1"] = R1.tolist()
        #         _calib_data["R2"] = R2.tolist()
        #         _calib_data["P1"] = P1_.tolist()
        #         _calib_data["P2"] = P2_.tolist()
            calib_data["Q"] = Q.tolist()
            calib_data["baseline"] = np.linalg.norm(T)
        #         _calib_data["image_size"] = list(image_size)
            with open(calib_path_out, "w") as _f:
                json.dump(calib_data, _f, indent=2)
        except Exception:
            pass

        map1x, map1y = cv2.initUndistortRectifyMap(K1, D1, R1, P1_, image_size, cv2.CV_32FC1)
        map2x, map2y = cv2.initUndistortRectifyMap(K2, D2, R2, P2_, image_size, cv2.CV_32FC1)

        left_out = cv2.remap(left_bgr, map1x, map1y, cv2.INTER_NEAREST)
        right_out = cv2.remap(right_bgr, map2x, map2y, cv2.INTER_NEAREST)
        calibrated = True

        out_img = make_undistort_preview(right_out, left_out)

    cv2.imwrite(out_path, out_img)
    cv2.imwrite(out1_path, right_out)
    cv2.imwrite(out2_path, left_out)
    print(json.dumps({"success": True, "calibrated": calibrated, "mode": "undistort", "size": image_size}), flush=True)
    sys.exit(0)


if __name__ == "__main__":
    main()
