"""Solve K230 camera intrinsics from checkerboard images using OpenCV."""

import argparse
import json
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError as error:
    raise SystemExit(
        "Missing dependency: {}. Install with: python -m pip install opencv-python numpy".format(error)
    )


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}


def parse_args():
    parser = argparse.ArgumentParser(
        description="Calibrate K230 intrinsics from 9x6 inner-corner chessboard images."
    )
    parser.add_argument("--images", type=Path, required=True,
                        help="Directory copied from the K230 sample directory")
    parser.add_argument("--output", type=Path,
                        default=Path("camera_intrinsics_640x360.json"),
                        help="Output calibration JSON path")
    parser.add_argument("--cols", type=int, default=9,
                        help="Checkerboard inner-corner columns")
    parser.add_argument("--rows", type=int, default=6,
                        help="Checkerboard inner-corner rows")
    parser.add_argument("--square-mm", type=float, default=20.0,
                        help="Measured checkerboard square size in millimetres")
    parser.add_argument("--width", type=int, default=640,
                        help="Expected capture image width")
    parser.add_argument("--height", type=int, default=360,
                        help="Expected capture image height")
    parser.add_argument("--min-images", type=int, default=15,
                        help="Minimum accepted checkerboard captures")
    return parser.parse_args()


def image_paths(images_dir):
    if not images_dir.is_dir():
        raise ValueError("Image directory does not exist: {}".format(images_dir))
    return sorted(
        path for path in images_dir.iterdir()
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    )


def find_corners(gray, pattern_size):
    if hasattr(cv2, "findChessboardCornersSB"):
        found, corners = cv2.findChessboardCornersSB(
            gray,
            pattern_size,
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE,
        )
        if found:
            return True, corners

    found, corners = cv2.findChessboardCorners(
        gray,
        pattern_size,
        flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE,
    )
    if not found:
        return False, None
    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        30,
        0.001,
    )
    return True, cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)


def object_points(columns, rows, square_mm):
    points = np.zeros((rows * columns, 3), np.float32)
    points[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2)
    points *= float(square_mm)
    return points


def reprojection_errors(object_sets, image_sets, rvecs, tvecs, matrix, distortion):
    errors = []
    for object_set, image_set, rotation, translation in zip(
            object_sets, image_sets, rvecs, tvecs):
        projected, _ = cv2.projectPoints(
            object_set, rotation, translation, matrix, distortion
        )
        observed_points = np.asarray(image_set, dtype=np.float64).reshape(-1, 2)
        projected_points = np.asarray(projected, dtype=np.float64).reshape(-1, 2)
        if observed_points.shape != projected_points.shape:
            raise ValueError(
                "Corner count mismatch: observed {} projected {}".format(
                    observed_points.shape[0], projected_points.shape[0]
                )
            )
        squared_error = np.sum((observed_points - projected_points) ** 2, axis=1)
        errors.append(float(np.sqrt(np.mean(squared_error))))
    return errors


def main():
    args = parse_args()
    if args.cols < 2 or args.rows < 2:
        raise ValueError("--cols and --rows must both be at least 2")
    if args.square_mm <= 0:
        raise ValueError("--square-mm must be positive")
    if args.width <= 0 or args.height <= 0:
        raise ValueError("--width and --height must be positive")

    pattern_size = (args.cols, args.rows)
    expected_size = (args.width, args.height)
    board_points = object_points(args.cols, args.rows, args.square_mm)
    accepted_object_sets = []
    accepted_image_sets = []
    accepted_names = []
    rejected = []

    for path in image_paths(args.images):
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            rejected.append({"file": path.name, "reason": "unreadable"})
            continue
        image_size = (int(image.shape[1]), int(image.shape[0]))
        if image_size != expected_size:
            rejected.append({
                "file": path.name,
                "reason": "unexpected size {}x{}".format(*image_size),
            })
            continue
        found, corners = find_corners(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), pattern_size)
        if not found:
            rejected.append({"file": path.name, "reason": "corners not found"})
            continue
        accepted_object_sets.append(board_points.copy())
        accepted_image_sets.append(corners)
        accepted_names.append(path.name)

    if len(accepted_names) < args.min_images:
        raise RuntimeError(
            "Only {}/{} usable images. Capture more varied, sharp chessboard views. Rejected: {}".format(
                len(accepted_names), args.min_images, len(rejected)
            )
        )

    rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        accepted_object_sets,
        accepted_image_sets,
        expected_size,
        None,
        None,
    )
    errors = reprojection_errors(
        accepted_object_sets, accepted_image_sets, rvecs, tvecs, matrix, distortion
    )
    output = {
        "model": "opencv_radtan",
        "image_size": {"width": args.width, "height": args.height},
        "checkerboard": {
            "inner_corners": {"columns": args.cols, "rows": args.rows},
            "square_size_mm": args.square_mm,
        },
        "camera_matrix": matrix.tolist(),
        "distortion_coefficients": distortion.reshape(-1).tolist(),
        "rms_reprojection_error_px": float(rms),
        "mean_image_reprojection_error_px": float(np.mean(errors)),
        "max_image_reprojection_error_px": float(np.max(errors)),
        "accepted_images": accepted_names,
        "per_image_reprojection_error_px": dict(zip(accepted_names, errors)),
        "rejected_images": rejected,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2), encoding="utf-8")

    print("Accepted images:", len(accepted_names))
    print("Rejected images:", len(rejected))
    print("RMS reprojection error: {:.3f} px".format(rms))
    print("Mean reprojection error: {:.3f} px".format(np.mean(errors)))
    print("Max reprojection error: {:.3f} px".format(np.max(errors)))
    print("Camera matrix:")
    print(matrix)
    print("Distortion:")
    print(distortion.reshape(-1))
    print("Saved:", args.output)


if __name__ == "__main__":
    main()
