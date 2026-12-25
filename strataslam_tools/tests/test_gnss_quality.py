"""What a GNSS receiver is worth along the route (ADR-0231)."""

from pathlib import Path

import numpy as np
import pytest
import yaml
from test_traversability import floor_map

from strataslam_tools import gnss_quality as gq
from strataslam_tools import mapio
from strataslam_tools import traversability as tv

KF_HEADER = "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n"


def route_map(root: Path, fixes: list[tuple[float, float, float, float]], stamps: np.ndarray,
              x: np.ndarray) -> Path:
    """A floor walked along x; `fixes`: (s, x, the sigma the receiver gave, its residual)."""
    fl = root / "floor_000"
    fl.mkdir(parents=True)
    (root / "manifest.yaml").write_text(yaml.safe_dump({"format_version": 1, "floors": [{"id": 0, "dir": "floor_000"}]}))
    (fl / "keyframes.csv").write_text(KF_HEADER + "".join(
        f"{i},{int(t * 1e9)},0,{px},0,0,0,0,0,1\n" for i, (t, px) in enumerate(zip(stamps, x, strict=True))))
    if fixes:
        rows = []
        for t, px, s, r in fixes:
            v = {c: 0.0 for c in mapio.GNSS_COLUMNS} | {
                "stamp_ns": int(t * 1e9), "cov_ee": s * s, "cov_nn": s * s, "covariance_known": 1, "x": px,
                "residual_horizontal_m": r, "residual_vertical_m": 0.0}
            rows.append(",".join("" if isinstance(v[c], float) and np.isnan(v[c]) else str(v[c])
                                 for c in mapio.GNSS_COLUMNS))
        (fl / "gps.csv").write_text(",".join(mapio.GNSS_COLUMNS) + "\n" + "\n".join(rows) + "\n")
    return root


def test_open_sky_a_wall_and_indoors(tmp_path: Path) -> None:
    # 100 s in the open, 100 s by a wall whose reflections the receiver only half admits, 100 s indoors.
    t = np.arange(0.0, 300.0)
    fixes = [(s, s, 1.0, 1.2) if s < 100 else (s, s, 3.0, 9.0) for s in t[:200]]
    r = gq.of_map(route_map(tmp_path, fixes, t, t))[0]
    opened, wall, indoors = slice(10, 90), slice(110, 190), slice(210, 300)
    assert (r.error[opened] < 2.5).all() and (r.trust[opened] > 0.6).all()
    assert (r.error[wall] > 6).all() and (r.trust[wall] < 0.2).all()
    assert np.isinf(r.error[indoors]).all() and (r.trust[indoors] == 0).all()


def test_a_parked_robot_saw_one_error(tmp_path: Path) -> None:
    # A good pass, and 50 s parked at the same place with a bad one: two samples, not 51.
    t = np.r_[np.arange(0.0, 10.0), np.arange(200.0, 250.0)]
    fixes = [(s, 0.0, 1.0, 1.0 if s < 100 else 5.0) for s in t]
    r = gq.of_map(route_map(tmp_path, fixes, t, np.zeros(len(t))))[0]
    k = gq.scale([mapio.read_gnss(tmp_path / "floor_000")])  # type: ignore[list-item]
    assert r.error[0] == pytest.approx(np.sqrt(2 * (k**2 + 0.5 + 12.5) / 3))


def test_without_a_georeference_only_the_receiver_tells(tmp_path: Path) -> None:
    t = np.arange(0.0, 20.0)
    r = gq.of_map(route_map(tmp_path, [(s, s, 1.0, np.nan) for s in t], t, t))[0]
    assert r.error == pytest.approx(np.full(20, np.sqrt(2.0)))
    assert r.trust == pytest.approx(np.full(20, 1 - np.exp(-2.0)))


def test_a_map_without_fixes_has_none(tmp_path: Path) -> None:
    t = np.arange(0.0, 20.0)
    assert gq.of_map(route_map(tmp_path, [], t, t)) == {}


def test_the_layers_and_the_route_are_written_and_go_away_with_the_fixes(tmp_path: Path) -> None:
    root = floor_map(tmp_path)
    fl = root / mapio.read_manifest(root)["floors"][0]["dir"]
    kf = mapio.read_keyframes(fl)
    plain = tv.build(root, tv.RobotLimits())[0][1]
    assert "gnss_trust" not in tv.read_layers(plain).values and not (plain / "gnss_route.csv").exists()
    row = {c: 0.0 for c in mapio.GNSS_COLUMNS} | {"cov_ee": 1.0, "cov_nn": 1.0, "covariance_known": 1,
                                                  "residual_horizontal_m": 1.0}
    (fl / "gps.csv").write_text(",".join(mapio.GNSS_COLUMNS) + "\n" + "".join(
        ",".join(str(v) for v in (row | {"stamp_ns": int(k[1]), "x": k[3], "y": k[4], "z": k[5]}).values()) + "\n"
        for k in kf))
    out = tv.build(root, tv.RobotLimits(), reuse=True)[0][1]
    v = tv.read_layers(out)
    trust, driven = v.values["gnss_trust"], v.values["driven"]
    assert (trust[driven < gq.REACH - 1] > 0.5).all()
    assert np.isnan(trust[driven > gq.REACH + 1]).all()
    lines = (out / "gnss_route.csv").read_text().splitlines()
    assert lines[0] == ",".join(gq.COLUMNS) and len(lines) == 1 + len(kf)
    (fl / "gps.csv").unlink()
    tv.build(root, tv.RobotLimits(), reuse=True)
    assert not (out / "gnss_route.csv").exists() and not (out / "gnss_trust.tif").exists()
