import json
import math

import numpy as np
import pytest

from bouncer.vision.transform import RigidTransform, fit_from_points


def random_rotation(rng):
    q = rng.normal(size=4)
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def angle_between(R1, R2):
    return math.degrees(math.acos(np.clip((np.trace(R1.T @ R2) - 1) / 2, -1.0, 1.0)))


def lab_like_points(rng, n=10):
    """Ball positions like the lab procedure's: a box of poses around the working face centre (base frame, m)."""
    return np.array([0.0, 0.40, 0.27]) + rng.uniform(-1, 1, (n, 3)) * [0.10, 0.07, 0.07]


def test_fit_recovers_a_random_transform_from_noisy_points():
    rng = np.random.default_rng(3)
    R, t = random_rotation(rng), rng.uniform(-0.5, 0.5, 3)
    B = lab_like_points(rng)
    A = (B - t) @ R                                   # tracker points: inverse of p_base = R p_tracker + t
    A_noisy = A + rng.normal(0, 0.001, A.shape)       # ~1 mm per axis, the tracker's noise
    T = fit_from_points(A_noisy, B)
    assert angle_between(T.R, R) < 1.0
    assert np.linalg.norm(T.t + T.R @ A.mean(0) - B.mean(0)) < 0.002     # the centre of the poses lands right
    # 30 coordinates less 6 fitted parameters at 1 mm each: rms ~ sqrt(3 x 24/30) mm ~ 1.5 mm
    assert 0.0010 < T.rms_m < 0.0022
    assert np.isclose(np.linalg.det(T.R), 1.0)


def test_fit_is_exact_on_exact_points_including_coplanar_ones():
    rng = np.random.default_rng(4)
    R, t = random_rotation(rng), rng.uniform(-0.5, 0.5, 3)
    for A in (rng.uniform(-0.2, 0.2, (6, 3)),
              np.column_stack([rng.uniform(-0.2, 0.2, (5, 2)), np.zeros(5)]),   # all in one plane
              np.array([[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0.0]])):              # the minimum: 3 points
        T = fit_from_points(A, A @ R.T + t)
        assert np.allclose(T.R, R, atol=1e-9)
        assert np.allclose(T.t, t, atol=1e-9)
        assert T.rms_m < 1e-9


def test_mirrored_points_give_a_proper_rotation_and_a_large_rms():
    # The best orthogonal map onto a mirror image is the mirror itself; the fit must still return a rotation (and
    # show the mismatch in the rms) rather than a reflection that would flip the ball's motion.
    rng = np.random.default_rng(5)
    A = rng.uniform(-0.2, 0.2, (8, 3))
    B = A * [-1.0, 1.0, 1.0]
    T = fit_from_points(A, B)
    assert np.isclose(np.linalg.det(T.R), 1.0)
    assert np.allclose(T.R.T @ T.R, np.eye(3))
    assert T.rms_m > 0.02


@pytest.mark.parametrize("A, B, match", [
    (np.zeros((2, 3)), np.zeros((2, 3)), "at least 3"),
    (np.zeros((4, 3)), np.zeros((5, 3)), "same shape"),
    (np.zeros((4, 2)), np.zeros((4, 2)), "N x 3"),
    (np.array([[0, 0, 0], [0.1, 0.1, 0], [0.2, 0.2, 0], [0.3, 0.3, 0.0]]), np.eye(4, 3), "one line"),   # collinear
    (np.array([[0, 0, 0], [0.1, 0, 0], [0.2, 0.001, 0], [0.3, 0, 0.0]]), np.eye(4, 3), "one line"),    # 1 mm off
    (np.eye(4, 3), np.array([[0, 0, 0], [0.1, 0, 0], [0.2, 0, 0], [0.3, 0, 0.0]]), "base points"),
    (np.array([[0, 0, 0], [0.1, 0, 0], [0, 0.1, np.nan]]), np.eye(3), "NaN"),
])
def test_degenerate_input_is_rejected(A, B, match):
    with pytest.raises(ValueError, match=match):
        fit_from_points(A, B)


def test_save_load_round_trip(tmp_path):
    rng = np.random.default_rng(6)
    T = RigidTransform(random_rotation(rng), rng.uniform(-1, 1, 3), "fit_from_points: 8 pairs", 0.0021)
    path = tmp_path / "calib" / "tracker_to_base.json"              # parent folder is created
    T.save(path)
    U = RigidTransform.load(path)
    assert np.array_equal(U.R, T.R) and np.array_equal(U.t, T.t)    # JSON floats round-trip exactly
    assert U.source == T.source and U.rms_m == T.rms_m
    p = rng.uniform(-1, 1, 3)
    assert np.allclose(U.apply(p), T.R @ p + T.t)

    RigidTransform(source="shift").save(path)                        # no rms
    assert RigidTransform.load(path).rms_m is None


@pytest.mark.parametrize("d, match", [
    ({"R": np.diag([-1.0, 1.0, 1.0]).tolist(), "t": [0, 0, 0]}, "reflection"),
    ({"R": (np.eye(3) * 1.01).tolist(), "t": [0, 0, 0]}, "orthonormal"),
    ({"R": np.eye(3).tolist()}, "needs"),
    ({"R": np.eye(2).tolist(), "t": [0, 0, 0]}, "3x3"),
    ({"R": np.eye(3).tolist(), "t": [0, 0, 0], "rms": 0.001}, "unknown"),
])
def test_load_rejects_bad_files(tmp_path, d, match):
    path = tmp_path / "t.json"
    path.write_text(json.dumps(d))
    with pytest.raises(ValueError, match=match):
        RigidTransform.load(path)


def test_from_shift_moves_the_point_and_keeps_the_axes():
    T = RigidTransform.from_shift([0.1, -0.2, 0.05], [0.0, 0.40, 0.25])
    assert np.array_equal(T.R, np.eye(3))
    assert np.allclose(T.apply([0.1, -0.2, 0.05]), [0.0, 0.40, 0.25])
    assert np.allclose(T.apply([0.2, -0.2, 0.30]), [0.1, 0.40, 0.50])
    assert T.rms_m is None and "shift" in T.source


def test_apply_takes_one_point_or_many():
    rng = np.random.default_rng(7)
    T = RigidTransform(random_rotation(rng), rng.uniform(-1, 1, 3))
    P = rng.uniform(-1, 1, (5, 3))
    assert np.allclose(T.apply(P), np.array([T.apply(p) for p in P]))


# ---- the CLI, bouncer/tools/fit_transform.py ----------------------------------------------------------------------------------

def write_pairs(path, A, B, extra_line=""):
    lines = ["# lab notes are skipped", "pose, tracker_x, tracker_y, tracker_z, base_x, base_y, base_z"]
    lines += [f"p{i}," + ",".join(f"{v:.6f}" for v in (*a, *b)) for i, (a, b) in enumerate(zip(A, B))]
    path.write_text("\n".join(lines + ([extra_line] if extra_line else [])) + "\n")
    return path


def test_fit_transform_reads_pairs_fits_and_writes(tmp_path, capsys):
    from bouncer.tools.fit_transform import main, read_pairs
    rng = np.random.default_rng(8)
    R, t = random_rotation(rng), rng.uniform(-0.5, 0.5, 3)
    B = lab_like_points(rng, 8)
    A = (B - t) @ R + rng.normal(0, 0.0005, B.shape)
    pairs = write_pairs(tmp_path / "pairs.csv", A, B)
    A2, B2 = read_pairs(pairs)
    assert np.allclose(A2, A, atol=1e-6) and np.allclose(B2, B, atol=1e-6)
    out = tmp_path / "calib" / "tracker_to_base.json"
    main([str(pairs), "--out", str(out)])
    assert "leave-one-out" in capsys.readouterr().out
    T = RigidTransform.load(out)
    assert angle_between(T.R, R) < 1.0 and T.rms_m < 0.0015 and "8 pairs" in T.source


def test_fit_transform_refuses_a_bad_fit_unless_forced(tmp_path):
    from bouncer.tools.fit_transform import main
    rng = np.random.default_rng(9)
    B = lab_like_points(rng, 8)
    A = B.copy()
    A[2] += [0.03, 0, 0]                              # one pose 3 cm off: rms well over 5 mm
    pairs, out = write_pairs(tmp_path / "pairs.csv", A, B), tmp_path / "t.json"
    with pytest.raises(SystemExit, match="not written"):
        main([str(pairs), "--out", str(out)])
    assert not out.exists()
    main([str(pairs), "--out", str(out), "--force"])
    assert out.exists()


def test_fit_transform_names_the_bad_line(tmp_path):
    from bouncer.tools.fit_transform import main
    rng = np.random.default_rng(10)
    B = lab_like_points(rng, 4)
    pairs = write_pairs(tmp_path / "pairs.csv", B, B, extra_line="p9,0.1,0.2,oops,0.1,0.2,0.3")
    with pytest.raises(SystemExit, match="line 7"):
        main([str(pairs), "--out", str(tmp_path / "t.json")])
    (tmp_path / "missing.csv").write_text("tracker_x,tracker_y,tracker_z,base_x,base_y\n1,2,3,4,5\n")
    with pytest.raises(SystemExit, match="missing columns"):
        main([str(tmp_path / "missing.csv")])
