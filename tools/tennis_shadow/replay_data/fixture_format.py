"""Format definition for the tennis mocap replay scatter fixture.

The fixture is one NPZ and contains no ball or robot positions.  This module keeps the key list,
the dtypes, the checksum rule and the structural checks in one place so the build-only generator
and the independent checker cannot drift apart.  It needs only numpy.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

SCHEMA = "x2-tennis-replay-scatter-v1"
METADATA_KEY = "metadata_json"
ARRAY_DTYPES = {
    "capture_s": np.dtype("<f8"),
    "receipt_s": np.dtype("<f8"),
    "due_s": np.dtype("<f8"),
    "lag_s": np.dtype("<f8"),
    "frame_id": np.dtype("<i8"),
    "frame_id_rel": np.dtype("<i4"),
    "ball_valid": np.dtype("|b1"),
    "robot_valid": np.dtype("|b1"),
    "residual_xyz_m": np.dtype("<f8"),
    "residual_supported": np.dtype("|b1"),
    "window_id": np.dtype("<i2"),
}
ARRAY_KEYS = tuple(ARRAY_DTYPES)


def array_sha256(array):
    """Stable content checksum: dtype and shape plus little-endian C-order bytes."""
    a = np.ascontiguousarray(array)
    if a.dtype.byteorder == ">":
        a = a.astype(a.dtype.newbyteorder("<"))
    digest = hashlib.sha256()
    digest.update(repr((a.dtype.str, a.shape)).encode("ascii"))
    digest.update(a.tobytes())
    return digest.hexdigest()


def load(path):
    """Load and reject extra arrays; allow_pickle is always false."""
    with np.load(Path(path), allow_pickle=False) as npz:
        expected = set(ARRAY_KEYS) | {METADATA_KEY}
        extra = set(npz.files) - expected
        missing = expected - set(npz.files)
        if extra:
            raise ValueError(f"{path}: unexpected arrays {sorted(extra)}")
        if missing:
            raise ValueError(f"{path}: missing arrays {sorted(missing)}")
        arrays = {key: np.array(npz[key], copy=True) for key in ARRAY_KEYS}
        metadata = json.loads(str(npz[METADATA_KEY]))
    return arrays, metadata


def validate(arrays, metadata, checksum=True):
    """Return a list of structural errors.  An empty list means the file is self-consistent."""
    errors = []

    def fail(message):
        errors.append(message)

    if metadata.get("schema") != SCHEMA:
        fail(f"schema {metadata.get('schema')!r} != {SCHEMA!r}")

    n = None
    for key, dtype in ARRAY_DTYPES.items():
        array = arrays.get(key)
        if array is None:
            fail(f"missing array {key}")
            continue
        if array.dtype != dtype:
            fail(f"{key}: dtype {array.dtype} != {dtype}")
        if key == "residual_xyz_m":
            if array.ndim != 2 or array.shape[1] != 3:
                fail(f"{key}: shape {array.shape} != (N, 3)")
        elif array.ndim != 1:
            fail(f"{key}: shape {array.shape} is not (N,)")
        if array.ndim >= 1:
            if n is None:
                n = array.shape[0]
            elif array.shape[0] != n:
                fail(f"{key}: length {array.shape[0]} != {n}")
    if errors:
        return errors
    assert n is not None

    counts = metadata.get("counts", {})
    if counts.get("delivered_frames") != n:
        fail(f"counts.delivered_frames {counts.get('delivered_frames')} != {n}")

    capture = arrays["capture_s"]
    receipt = arrays["receipt_s"]
    due = arrays["due_s"]
    lag = arrays["lag_s"]
    for key, array in (("capture_s", capture), ("receipt_s", receipt),
                       ("due_s", due), ("lag_s", lag)):
        if not np.all(np.isfinite(array)):
            fail(f"{key}: non-finite value")
    if np.any(capture < 0):
        fail("capture_s: negative value")
    if n and abs(float(capture[0])) > 1e-12:
        fail(f"capture_s[0] {capture[0]!r} is not the time origin")
    if np.any(lag < 0):
        fail("lag_s: negative relative lag")
    if np.any(receipt < capture - 1e-12):
        fail("receipt_s: capture is in the future at delivery")
    if not np.allclose(lag, receipt - capture, rtol=0.0, atol=2e-12):
        fail("lag_s != receipt_s - capture_s")
    if not np.array_equal(due, np.maximum.accumulate(receipt)):
        fail("due_s != maximum.accumulate(receipt_s)")
    if np.any(due < receipt - 1e-12):
        fail("due_s: earlier than receipt_s")
    if np.any(due < capture - 1e-12):
        fail("due_s: earlier than capture_s")

    frame_id = arrays["frame_id"]
    frame_id_rel = arrays["frame_id_rel"]
    if n and int(frame_id_rel[0]) != 0:
        fail("frame_id_rel[0] is not 0")
    if np.any(frame_id_rel != frame_id - frame_id[0]):
        fail("frame_id_rel != frame_id - frame_id[0]")

    steps_id = np.diff(frame_id)
    steps_capture = np.diff(capture)
    steps_receipt = np.diff(receipt)
    n_id = int(np.sum(steps_id <= 0))
    n_capture = int(np.sum(steps_capture < -1e-12))
    n_receipt = int(np.sum(steps_receipt < -1e-12))
    if n_id != counts.get("nonmonotonic_frame_id_steps"):
        fail(f"nonmonotonic frame_id steps {n_id} != "
             f"{counts.get('nonmonotonic_frame_id_steps')}")
    if n_capture != counts.get("nonmonotonic_capture_steps"):
        fail(f"nonmonotonic capture steps {n_capture} != "
             f"{counts.get('nonmonotonic_capture_steps')}")
    if n_receipt != counts.get("nonmonotonic_receipt_steps"):
        fail(f"nonmonotonic receipt steps {n_receipt} != "
             f"{counts.get('nonmonotonic_receipt_steps')}")

    residual = arrays["residual_xyz_m"]
    supported = arrays["residual_supported"]
    window_id = arrays["window_id"]
    ball_valid = arrays["ball_valid"]
    robot_valid = arrays["robot_valid"]
    if not np.all(np.isfinite(residual[supported])):
        fail("residual_xyz_m: non-finite supported value")
    if np.any(residual[~supported] != 0):
        fail("residual_xyz_m: uncovered samples must be exactly zero")
    if np.any(supported & ~(ball_valid & robot_valid)):
        fail("residual support includes a frame whose ball or robot is invalid")
    if np.any(window_id[supported] < 0):
        fail("supported sample has no window_id")
    if np.any(window_id[~supported] != -1):
        fail("unsupported sample has a window_id")
    n_windows = counts.get("flight_windows")
    if n_windows is not None:
        present = {int(v) for v in window_id[supported]}
        if present != set(range(int(n_windows))):
            fail(f"window_id values {sorted(present)} != 0..{int(n_windows) - 1}")
    if int(supported.sum()) != counts.get("supported_residual_frames"):
        fail(f"supported frames {int(supported.sum())} != "
             f"{counts.get('supported_residual_frames')}")

    if checksum:
        checks = metadata.get("array_sha256", {})
        for key in ARRAY_KEYS:
            if checks.get(key) != array_sha256(arrays[key]):
                fail(f"{key}: array_sha256 mismatch")
    return errors
