"""Map reading, export and the CLI parser."""

import shutil
import struct
from pathlib import Path

import numpy as np
import pytest
from conftest import require_open3d

from strataslam_tools import cli, mapio


def make_map(root: Path) -> Path:
    (root / "floor_000").mkdir(parents=True)
    (root / "manifest.yaml").write_text(
        "strataslam_version: 0.2.0\nformat_version: 1\nprofile: profile.yaml\ntransitions: transitions.yaml\n"
        "floors:\n  - {id: 0, dir: floor_000, keyframes: 2}\n"
    )
    (root / "profile.yaml").write_text("strataslam: {version: 1}\n")
    (root / "transitions.yaml").write_text("transitions: []\n")
    (root / "floor_000" / "metadata.yaml").write_text("floor_id: 0\n")
    (root / "floor_000" / "keyframes.csv").write_text(
        "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n0,1000000000,0,0,0,1.2,0,0,0,1\n1,2000000000,0,1,0,1.2,0,0,0,1\n"
    )
    (root / "floor_000" / "edges.csv").write_text(
        "type,from,to,measurement,info_dim,information\nodometry,0,1,1;0;0;0;0;0;1,1,2.5\n"
    )
    pts = np.random.default_rng(0).uniform(-2, 2, (50, 3)).astype(np.float32)
    mapio.write_pcd(root / "floor_000" / "floor_cloud.pcd", pts.astype(np.float64))
    return root


def test_validate_and_read(tmp_path: Path) -> None:
    root = make_map(tmp_path / "map")
    assert mapio.validate_map(root) == []
    kf = mapio.read_keyframes(root / "floor_000")
    assert kf.shape == (2, 10) and kf[1, 3] == 1.0
    edges = mapio.read_edges(root / "floor_000")
    assert edges[0]["type"] == "odometry" and edges[0]["info_dim"] == 1 and edges[0]["information"] == [2.5]
    assert mapio.read_unreliable(root / "floor_000") == {}
    (root / "floor_000" / "unreliable.csv").write_text("keyframe,state\n1,degraded\n")  # ADR-0193
    assert mapio.validate_map(root) == [] and mapio.read_unreliable(root / "floor_000") == {1: "degraded"}


def test_the_trajectory_has_the_route_driven_again(tmp_path: Path) -> None:
    """ADR-0135: the scans anchored on a keyframe instead of added are in the trajectory, in time order."""
    root = make_map(tmp_path / "map")
    assert mapio.read_revisits(root / "floor_000").shape == (0, 9)
    assert mapio.read_trajectory(root / "floor_000")[:, 0].tolist() == [1e9, 2e9]
    (root / "floor_000" / "revisits.csv").write_text(
        "stamp_ns,anchor,x,y,z,qx,qy,qz,qw\n3000000000,0,0.1,0,1.2,0,0,0,1\n1500000000,1,0.5,0,1.2,0,0,0,1\n"
    )
    assert mapio.validate_map(root) == []
    traj = mapio.read_trajectory(root / "floor_000")
    assert traj.shape == (4, 8)
    assert traj[:, 0].tolist() == [1e9, 1.5e9, 2e9, 3e9]
    assert traj[1, 1] == 0.5 and traj[3, 1] == 0.1


GPS_HEADER = ",".join(mapio.GNSS_COLUMNS) + "\n"


def test_the_gnss_files_are_read_and_checked(tmp_path: Path) -> None:
    """ADR-0191: gps.csv column by column (an empty residual is NaN), georef.yaml as written, the map to ENU."""
    root = make_map(tmp_path / "map")
    assert mapio.read_gnss(root / "floor_000") is None and mapio.read_georef(root) is None
    (root / "floor_000" / "gps.csv").write_text(
        GPS_HEADER + "1500000000,40.28,-3.82,712,0,4,0,0,4,0,9,1,-0.2,0.1,0.3,1,0.3,0.1,1.5,0.4,-0.2,1\n"
        "1600000000,40.28,-3.82,712,-1,0,0,0,0,0,0,0,-0.2,0.1,0.3,1,0.4,0.1,1.5,,,0\n")
    (root / "georef.yaml").write_text(
        "georeferenced: true\norigin: {latitude_deg: 40.28, longitude_deg: -3.82, altitude_m: 711}\nheading_deg: 90\n")
    assert mapio.validate_map(root) == []
    g = mapio.read_gnss(root / "floor_000")
    assert g is not None and g["keyframe"].tolist() == [1, 1] and g["used"].tolist() == [1, 0]
    assert g["residual_horizontal_m"][0] == 0.4 and np.isnan(g["residual_horizontal_m"][1])
    geo = mapio.read_georef(root)
    assert geo is not None and geo["georeferenced"]
    assert np.allclose(mapio.map_to_enu(geo, np.array([[1.0, 0.0, 2.0]])), [[0.0, 1.0, 2.0]])
    (root / "floor_000" / "gps.csv").write_text(
        GPS_HEADER + "1500000000,40.28,-3.82,712,0,4,0,0,4,0,9,1,-0.2,0.1,0.3,7,0.3,0.1,1.5,0.4,-0.2,1\n")
    assert any("gps.csv: keyframe 7 is not" in p for p in mapio.validate_map(root))
    (root / "floor_000" / "gps.csv").write_text(GPS_HEADER + "1,2,3\n")
    assert any("gps.csv: expected 22 columns" in p for p in mapio.validate_map(root))


def test_unknown_format_version_and_missing_files(tmp_path: Path) -> None:
    root = make_map(tmp_path / "map")
    (root / "manifest.yaml").write_text("strataslam_version: x\nformat_version: 99\nfloors: []\n")
    assert "unsupported map format version 99" in mapio.validate_map(root)[0]
    assert "missing" in mapio.validate_map(tmp_path / "nothing")[0]


def _cut_cloud(clouds: Path) -> None:
    """Keyframe 0's cloud whole, keyframe 1's one byte short."""
    clouds.mkdir()
    for k in (0, 1):
        mapio.write_pcd(clouds / f"{k}.pcd", np.zeros((10, 3)))
    assert not mapio.cut_short(clouds / "0.pcd")
    (clouds / "1.pcd").write_bytes((clouds / "1.pcd").read_bytes()[:-1])


def test_a_map_whose_files_disagree_is_invalid(tmp_path: Path) -> None:
    """A map damaged after it was written is reported, the file named (audit ROB-07): as the C++ reader."""
    cases = {
        "keyframes.csv has 1": lambda r: (r / "floor_000" / "keyframes.csv").write_text(
            "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n0,1000000000,0,0,0,1.2,0,0,0,1\n"),
        "listed twice": lambda r: (r / "floor_000" / "keyframes.csv").write_text(
            "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n0,1,0,0,0,1.2,0,0,0,1\n0,2,0,1,0,1.2,0,0,0,1\n"),
        "not finite": lambda r: (r / "floor_000" / "keyframes.csv").write_text(
            "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n0,1,0,nan,0,1.2,0,0,0,1\n1,2,0,1,0,1.2,0,0,0,1\n"),
        "no unit quaternion": lambda r: (r / "floor_000" / "keyframes.csv").write_text(
            "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n0,1,0,0,0,1.2,0,0,0,3\n1,2,0,1,0,1.2,0,0,0,1\n"),
        "7.pcd: keyframe 7": lambda r: ((r / "floor_000" / "clouds").mkdir(),
                                        (r / "floor_000" / "clouds" / "7.pcd").write_text("")),
        "keyframe 9 is not": lambda r: (r / "floor_000" / "edges.csv").write_text(
            "type,from,to,measurement,info_dim,information\nodometry,0,9,1;0;0;0;0;0;1,1,2.5\n"),
        "revisits.csv: keyframe 5 is not": lambda r: (r / "floor_000" / "revisits.csv").write_text(
            "stamp_ns,anchor,x,y,z,qx,qy,qz,qw\n3000000000,5,0,0,1.2,0,0,0,1\n"),
        "revisit of keyframe 0 has no unit": lambda r: (r / "floor_000" / "revisits.csv").write_text(
            "stamp_ns,anchor,x,y,z,qx,qy,qz,qw\n3000000000,0,0,0,1.2,0,0,0,2\n"),
        "transition with a number": lambda r: (r / "transitions.yaml").write_text(
            "transitions:\n  - {type: stairs, from: 0, to: 0, delta_z: .nan, covariance: [], relative: ~}\n"),
        "unreliable.csv: keyframe 4 is not": lambda r: (r / "floor_000" / "unreliable.csv").write_text(
            "keyframe,state\n1,degraded\n4,lost\n"),
        "neither degraded nor lost": lambda r: (r / "floor_000" / "unreliable.csv").write_text(
            "keyframe,state\n1,shaky\n"),
        "1.pcd: truncated": lambda r: _cut_cloud(r / "floor_000" / "clouds"),
        "1.bin: truncated": lambda r: ((r / "floor_000" / "lidar").mkdir(), (r / "floor_000" / "lidar" / "1.bin")
                                       .write_bytes(b"ESLM" + struct.pack("<IIQ", 1, 2, 100) + b"\0" * 99)),
        "information size does not": lambda r: (r / "floor_000" / "edges.csv").write_text(
            "type,from,to,measurement,info_dim,information\nodometry,0,1,1;0;0;0;0;0;1,2,2.5\n"),
        "a transition with a number that is not": lambda r: (r / "transitions.yaml").write_text(
            "transitions:\n  - {type: stairs, from: 0, to: 0, delta_z: 3, covariance: [], at_to: [1, .inf, 0]}\n"),
        "is no type of edge": lambda r: (r / "floor_000" / "edges.csv").write_text(
            "type,from,to,measurement,info_dim,information\nbogus,0,1,1;0;0;0;0;0;1,1,2.5\n"),
        "keyframe 999999 is not in the map": lambda r: (r / "transitions.yaml").write_text(
            "transitions:\n  - {type: stairs, from: 7, to: 0, kf_before: 5, kf_after: 999999}\n"),
        "gravity must be three finite": lambda r: (r / "floor_000" / "metadata.yaml").write_text(
            "floor_id: 0\ngravity: [0, .nan, -1]\n"),
        "floor_id must be a whole number": lambda r: (r / "floor_000" / "metadata.yaml").write_text("floor_id: one\n"),
        "altitude_m must be a finite number": lambda r: (r / "floor_000" / "metadata.yaml").write_text(
            "floor_id: 0\naltitude_m: high\n"),
        "placement must be": lambda r: (r / "floor_000" / "metadata.yaml").write_text(
            "floor_id: 0\nplacement: {theta: 0, t: [0, 0, .inf]}\n"),
        "calibration.yaml: missing": lambda r: (r / "manifest.yaml").write_text(
            (r / "manifest.yaml").read_text() + "calibration: calibration.yaml\n"),
        "floors must be a list": lambda r: (r / "manifest.yaml").write_text("strataslam_version: x\nformat_version: 1\n"),
        "each with its dir": lambda r: (r / "manifest.yaml").write_text("format_version: 1\nfloors:\n  - {id: 0}\n"),
        "manifest.yaml: not YAML": lambda r: (r / "manifest.yaml").write_text("format_version: 1\nfloors:\n  - {id: 0, d"),
        "transitions must be a list": lambda r: (r / "transitions.yaml").write_text("transitions: 3\n"),
    }
    for i, (said, damage) in enumerate(cases.items()):
        root = make_map(tmp_path / f"map{i}")
        damage(root)
        problems = mapio.validate_map(root)
        assert any(said in p for p in problems), (said, problems)
    # A floor left without keyframes is not saved, the transition to it is (and `mode: single` has one floor).
    root = make_map(tmp_path / "left")
    (root / "transitions.yaml").write_text("transitions:\n  - {type: ramp, from: 0, to: 7, kf_before: 1, kf_after: 5}\n")
    assert mapio.validate_map(root) == []
    (tmp_path / "empty").mkdir()
    (tmp_path / "empty" / "manifest.yaml").write_text("")
    assert "not a YAML map" in mapio.validate_map(tmp_path / "empty")[0]


@pytest.mark.parametrize("colored", [False, True])
def test_pcd_ply_writers_roundtrip_and_open3d_reads_them(tmp_path: Path, colored: bool) -> None:
    o3d = require_open3d()
    rng = np.random.default_rng(2)
    pts = rng.uniform(-3, 3, (200, 3)).astype(np.float32).astype(np.float64)
    cols = rng.integers(0, 255, (200, 3), dtype=np.uint8) if colored else None
    for write, read, name in ((mapio.write_pcd, mapio.read_pcd, "a.pcd"), (mapio.write_ply, mapio.read_ply, "a.ply")):
        write(tmp_path / name, pts, cols)
        back, bc = read(tmp_path / name)
        assert np.array_equal(back, pts)
        assert (bc is None) == (cols is None)
        if cols is not None:
            assert np.array_equal(bc, cols)
        cloud = o3d.io.read_point_cloud(str(tmp_path / name))
        assert np.allclose(np.asarray(cloud.points), pts, atol=1e-6)


def test_a_map_that_lacks_what_it_was_written_with_is_invalid(tmp_path: Path) -> None:
    """ADR-0284: the manifest counts the rows and files of each floor, as the C++ reader checks them."""
    counts = "edges: 1, clouds: 2, depth_clouds: 0, visual: 0, lidar: 0, revisits: 0, gps: 0, unreliable: 1, floor_cloud: 1"

    def counted(root: Path) -> Path:
        make_map(root)
        (root / "manifest.yaml").write_text(
            "strataslam_version: 1.6.0\nformat_version: 1\nprofile: profile.yaml\ntransitions: transitions.yaml\n"
            f"transition_count: 1\nfloor_count: 1\nfloors:\n  - {{id: 0, dir: floor_000, keyframes: 2, {counts}}}\n"
        )
        (root / "transitions.yaml").write_text("transitions:\n  - {type: ramp, from: 0, to: 7, kf_before: 1, kf_after: 5}\n")
        (root / "floor_000" / "unreliable.csv").write_text("keyframe,state\n1,degraded\n")
        (root / "floor_000" / "clouds").mkdir()
        for k in (0, 1):
            mapio.write_pcd(root / "floor_000" / "clouds" / f"{k}.pcd", np.zeros((10, 3)))
        return root

    assert mapio.validate_map(counted(tmp_path / "whole")) == []
    header = "type,from,to,measurement,info_dim,information\n"
    cases = {
        "lists 2 clouds, the map has 1": lambda r: (r / "floor_000" / "clouds" / "1.pcd").unlink(),
        "lists 1 floor_cloud, the map has 0": lambda r: (r / "floor_000" / "floor_cloud.pcd").unlink(),
        "lists 1 edges, the map has 0": lambda r: (r / "floor_000" / "edges.csv").write_text(header),
        "lists 1 unreliable, the map has 0": lambda r: (r / "floor_000" / "unreliable.csv").unlink(),
        "lists 1 transitions, the map has 0": lambda r: (r / "transitions.yaml").write_text("transitions: []\n"),
        "1 floors of 2": lambda r: (r / "manifest.yaml").write_text(
            (r / "manifest.yaml").read_text().replace("floor_count: 1", "floor_count: 2")),
    }
    for i, (said, damage) in enumerate(cases.items()):
        root = counted(tmp_path / f"map{i}")
        damage(root)
        problems = mapio.validate_map(root)
        assert any(said in p for p in problems), (said, problems)


def test_a_pcd_with_what_the_map_says_of_each_point_reads(tmp_path: Path) -> None:
    """ADR-0193: x y z, rgb packed in a float as PCL writes it, the map's channels, and an unknown field."""
    dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("rgb", "<f4"),
                      ("floor", "<i4"), ("keyframe", "<u4"), ("seen", "<u2"), ("range", "<f4")])
    arr = np.zeros(3, dtype=dtype)
    arr["x"], arr["y"], arr["z"] = [1, 2, 3], [4, 5, 6], [7, 8, 9]
    arr["rgb"] = np.array([0x102030, 0x405060, 0x708090], dtype="<u4").view("<f4")
    arr["floor"], arr["keyframe"], arr["seen"], arr["range"] = [-1, 0, 2], [5, 6, 7], [1, 2, 40], [0.5, 1.5, 2.5]
    head = ("VERSION 0.7\nFIELDS x y z intensity rgb floor keyframe seen range\nSIZE 4 4 4 4 4 4 4 2 4\n"
            "TYPE F F F F F I U U F\nCOUNT 1 1 1 1 1 1 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA binary\n")
    path = tmp_path / "m.pcd"
    path.write_bytes(head.encode() + arr.tobytes())
    pts, cols = mapio.read_pcd(path)
    assert np.array_equal(pts[:, 2], [7, 8, 9])
    assert cols is not None and cols[1].tolist() == [0x40, 0x50, 0x60]
    f = mapio.read_pcd_fields(path)
    assert f["floor"].tolist() == [-1, 0, 2] and f["seen"].tolist() == [1, 2, 40]
    assert f["keyframe"].dtype == np.uint32 and np.allclose(f["range"], [0.5, 1.5, 2.5])
    path.write_bytes(head.encode() + arr.tobytes()[:-4])
    with pytest.raises(mapio.MapFormatError):
        mapio.read_pcd(path)


def test_export_converts_floor_clouds(tmp_path: Path) -> None:
    root = make_map(tmp_path / "map")
    assert cli.main(["export", str(root), "--format", "ply"]) == 0
    pts, _ = mapio.read_ply(root / "export" / "floor_000.ply")
    assert pts.shape == (50, 3)
    assert cli.main(["export", str(tmp_path / "missing"), "--format", "ply"]) == 1
    assert cli.main(["export", str(root)]) == 0  # default format
    pts_pcd, _ = mapio.read_pcd(root / "export" / "floor_000.pcd")
    assert pts_pcd.shape == pts.shape
    # A PCD keeps every field of its points (ADR-0193).
    src = root / "floor_000" / "floor_cloud.pcd"
    head = b"VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\n"
    src.write_bytes(head + b"POINTS 1\nDATA binary\n" + np.array([1, 2, 3, 7], dtype="<f4").tobytes())
    assert cli.main(["export", str(root)]) == 0
    assert mapio.read_pcd_fields(root / "export" / "floor_000.pcd")["intensity"].tolist() == [7.0]


def test_export_takes_the_fused_building_or_else_the_one_saved_with_the_map(tmp_path: Path) -> None:
    root = make_map(tmp_path / "map")
    placed = np.asarray([[1.0, 2.0, 3.0]] * 4, dtype=np.float32)
    mapio.write_pcd(root / "global_cloud.pcd", placed, None)  # as the odometry left the floors
    assert cli.main(["export", str(root), "--format", "ply"]) == 0
    pts, _ = mapio.read_ply(root / "export" / "global_cloud.ply")
    assert pts.shape == (4, 3)
    (root / "fused").mkdir()
    mapio.write_pcd(root / "fused" / "global_cloud.pcd", placed[:2], None)  # refined by `strataslam fuse`
    assert cli.main(["export", str(root), "--format", "ply"]) == 0
    pts, _ = mapio.read_ply(root / "export" / "global_cloud.ply")
    assert pts.shape == (2, 3)


def test_export_says_when_the_building_is_not_fused(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    root = make_map(tmp_path / "map")
    cloud = np.zeros((4, 3), dtype=np.float32)
    mapio.write_pcd(root / "global_cloud.pcd", cloud, None)
    assert cli.main(["export", str(root)]) == 0
    assert "strataslam fuse" not in capsys.readouterr().out  # one floor: nothing to align
    shutil.copytree(root / "floor_000", root / "floor_001")
    (root / "floor_001" / "metadata.yaml").write_text("floor_id: 1\n")
    manifest = root / "manifest.yaml"
    manifest.write_text(manifest.read_text() + "  - {id: 1, dir: floor_001, keyframes: 2}\n")
    assert cli.main(["export", str(root)]) == 0
    assert f"strataslam fuse {root}" in capsys.readouterr().out
    (root / "fused").mkdir()
    mapio.write_pcd(root / "fused" / "global_cloud.pcd", cloud, None)
    assert cli.main(["export", str(root)]) == 0
    assert "strataslam fuse" not in capsys.readouterr().out


def test_eval_on_a_tiny_map(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    root = make_map(tmp_path / "map")
    gt = tmp_path / "gt"
    gt.mkdir()
    rows = [[t, t, 0.0, 1.2, 0, 0, 0, 1] for t in np.linspace(0.5, 2.5, 21)]
    np.savetxt(gt / "trajectory.tum", np.asarray(rows))
    # Three keyframes are needed for an alignment; add one.
    kf = root / "floor_000" / "keyframes.csv"
    kf.write_text(kf.read_text() + "2,1500000000,0,0.5,0,1.2,0,0,0,1\n")
    manifest = root / "manifest.yaml"
    manifest.write_text(manifest.read_text().replace("keyframes: 2", "keyframes: 3"))
    assert cli.main(["eval", str(root), "--gt", str(gt), "--json"]) == 0
    out = capsys.readouterr().out
    assert '"ate_rmse_m"' in out and '"keyframes": 3.0' in out


def two_floor_map(root: Path, placement_1: str | None) -> Path:
    """Floor 0 at the origin and floor 1, 4 m up and turned 90 degrees, each keyframe in its floor's frame."""
    make_map(root)
    (root / "manifest.yaml").write_text(
        "strataslam_version: 0.5.0\nformat_version: 1\nprofile: profile.yaml\ntransitions: transitions.yaml\n"
        "floors:\n  - {id: 0, dir: floor_000, keyframes: 4}\n  - {id: 1, dir: floor_001, keyframes: 4}\n"
    )
    (root / "floor_001").mkdir()
    head = "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n"
    (root / "floor_000" / "keyframes.csv").write_text(
        head + "".join(f"{i},{i + 1}000000000,0,{i},{i % 2},0,0,0,0,1\n" for i in range(4)))
    (root / "floor_001" / "keyframes.csv").write_text(
        head + "".join(f"{i + 4},{i + 5}000000000,0,{i},{i % 2},0,0,0,0,1\n" for i in range(4)))
    (root / "floor_001" / "edges.csv").write_text("type,from,to,measurement,info_dim,information\n")
    (root / "floor_000" / "metadata.yaml").write_text("floor_id: 0\nplacement:\n  theta: 0\n  t: [0, 0, 0]\n")
    (root / "floor_001" / "metadata.yaml").write_text(
        "floor_id: 1\n" + (f"placement: {placement_1}\n" if placement_1 is not None else ""))
    return root


def two_floor_truth(gt: Path) -> Path:
    gt.mkdir()
    rows = [[i + 1.0, i, i % 2, 0.0, 0, 0, 0, 1] for i in range(4)]
    rows += [[i + 5.0, -(i % 2), i, 4.0, 0, 0, 0, 1] for i in range(4)]  # floor 1: R(90 deg) p + (0, 0, 4)
    np.savetxt(gt / "trajectory.tum", np.asarray(rows))
    return gt


def test_eval_places_the_floors_of_an_unfused_map_where_the_odometry_left_them(
        tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    root = two_floor_map(tmp_path / "map", "{theta: 1.5707963267948966, t: [0, 0, 4]}")
    th, t = mapio.read_placements(root)[1]
    assert th == pytest.approx(np.pi / 2) and t.tolist() == [0.0, 0.0, 4.0]
    gt = two_floor_truth(tmp_path / "gt")
    assert cli.main(["eval", str(root), "--gt", str(gt), "--json"]) == 0
    out = capsys.readouterr().out
    rmse = float(out.split('"ate_rmse_m": ')[1].split(",")[0])
    assert rmse < 1e-6 and '"fused": 0.0' in out


def test_eval_refuses_an_unfused_floor_without_placement(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    for placement in (None, "null"):  # a map from before the field, and a floor that was not placed
        root = two_floor_map(tmp_path / f"map_{placement}", placement)
        assert 1 not in mapio.read_placements(root)
        gt = tmp_path / f"gt_{placement}"
        assert cli.main(["eval", str(root), "--gt", str(two_floor_truth(gt))]) == 1
        assert "floors [1] have no fused transform and no placement" in capsys.readouterr().err
        # Fused, the same map is evaluated: the fused transform places floor 1.
        (root / "fused").mkdir()
        (root / "fused" / "floor_transforms.yaml").write_text(
            "floors:\n  - {floor: 0, theta: 0, t: [0, 0, 0]}\n  - {floor: 1, theta: 1.5707963267948966, t: [0, 0, 4]}\n")
        assert cli.main(["eval", str(root), "--gt", str(gt), "--json"]) == 0
        assert '"fused": 1.0' in capsys.readouterr().out


def test_a_floor_not_placed_is_no_placement_and_no_fused_transform(tmp_path: Path) -> None:
    # Reached across a turn nothing measured (ADR-0170): where the odometry left it is written, but it is no placement,
    # and a fusion that could not place it says so.
    root = two_floor_map(tmp_path / "map", "{theta: 0, t: [40, 30, 4]}\nplaced: false")
    assert 1 not in mapio.read_placements(root) and 0 in mapio.read_placements(root)
    (root / "fused").mkdir()
    (root / "fused" / "floor_transforms.yaml").write_text(
        "floors:\n  - {floor: 0, theta: 0, t: [0, 0, 0]}\n  - {floor: 1, theta: 0, t: [40, 30, 4], placed: false}\n")
    assert list(mapio.read_fused(root)) == [0]


def test_eval_counts_a_loop_between_the_wrong_places_of_one_floor(
        tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    # Both ends on floor 0 (the floor labels see nothing wrong), but the loop measured the place 3 m away.
    root = two_floor_map(tmp_path / "map", "{theta: 1.5707963267948966, t: [0, 0, 4]}")
    gt = two_floor_truth(tmp_path / "gt")
    head = "type,from,to,measurement,info_dim,information\n"
    info = ";".join(["1"] * 21)
    right = "loop,0,2,2;0;0;0;0;0;1,6," + info + "\n"  # keyframe 2 is 2 m ahead of keyframe 0, same heading
    (root / "floor_000" / "edges.csv").write_text(head + right)
    assert cli.main(["eval", str(root), "--gt", str(gt), "--json"]) == 0
    out = capsys.readouterr().out
    assert '"false_loops": 0.0' in out and '"loops_checked": 1.0' in out
    (root / "floor_000" / "edges.csv").write_text(head + right + "loop,0,3,0;1;0;0;0;0;1,6," + info + "\n")
    assert cli.main(["eval", str(root), "--gt", str(gt), "--json"]) == 0
    out = capsys.readouterr().out
    assert '"false_loops": 1.0' in out
    worst = float(out.split('"loop_err_worst_m": ')[1].split(",")[0].split("}")[0])
    assert worst == pytest.approx(3.0)


def test_parser_covers_every_command() -> None:
    p = cli.build_parser()
    for argv in (["doctor", "p.yaml", "--bag", "b", "--json"], ["map", "p.yaml"], ["fuse", "m", "--anchors", "a.yaml"],
                 ["export", "m", "--format", "pcd"], ["traversability", "m", "--max-step", "0.1"], ["eval", "m", "--gt", "g"], ["vocab", "train", "imgs", "--out", "v.bin"]):
        assert p.parse_args(argv).command == argv[0]
    assert p.parse_args(["export", "m"]).format == "pcd"  # PCD unless asked otherwise
    with pytest.raises(SystemExit):
        p.parse_args(["export", "m", "--format", "obj"])


def test_core_tools_are_found_through_cmake_prefix_path(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    # colcon lists the plain-CMake strataslam_core only in CMAKE_PREFIX_PATH (found by the user walkthrough).
    exe = tmp_path / "lib" / "strataslam_core" / "strataslam_fuse_test_tool"
    exe.parent.mkdir(parents=True)
    exe.write_text("#!/bin/sh\n")
    exe.chmod(0o755)
    monkeypatch.setenv("AMENT_PREFIX_PATH", "")
    monkeypatch.setenv("CMAKE_PREFIX_PATH", str(tmp_path))
    assert cli._find_tool("strataslam_fuse_test_tool", "strataslam_core") == str(exe)
    monkeypatch.setenv("CMAKE_PREFIX_PATH", "")
    with pytest.raises(SystemExit):
        cli._find_tool("strataslam_fuse_test_tool", "strataslam_core")


def test_a_missing_tool_says_how_to_make_it_found(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    # A new terminal without the workspace sourced: the message names the command that fixes it.
    monkeypatch.setenv("PATH", "")
    monkeypatch.setenv("AMENT_PREFIX_PATH", "")
    monkeypatch.setenv("CMAKE_PREFIX_PATH", "")
    with pytest.raises(SystemExit) as e:
        cli._find_tool("strataslam_fuse_test_tool", "strataslam_core")
    assert "install/setup.bash" in str(e.value) and "build/strataslam_core" in str(e.value)


def test_doctor_without_ros_says_to_source_it(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    from strataslam_tools import doctor

    def no_ros(*_a: object, **_k: object) -> tuple[int, str]:
        raise ModuleNotFoundError("No module named 'rclpy'")

    monkeypatch.setattr(doctor, "run", no_ros)
    assert cli.main(["doctor", "p.yaml"]) == 3
    err = capsys.readouterr().err
    assert "source /opt/ros/jazzy/setup.bash" in err and "Traceback" not in err


def test_fuse_passes_same_level_and_stacking_to_the_tool(monkeypatch: pytest.MonkeyPatch) -> None:
    # docs/user/fusion.md tells users to run `strataslam fuse <map> --same-level 2,3`.
    calls: list[list[str]] = []
    monkeypatch.setattr(cli, "_find_tool", lambda name, package: "/bin/" + name)
    monkeypatch.setattr(cli.subprocess, "call", lambda cmd: calls.append(cmd) or 0)
    assert cli.main(["fuse", "m", "--same-level", "2,3;0,4", "--stacking", "off"]) == 0
    assert calls[0][-4:] == ["--same-level", "2,3;0,4", "--stacking", "off"]
    assert cli.main(["fuse", "m", "--floor-height-prior", "3.9"]) == 0
    assert cli.main(["fuse", "m", "--floor-height-prior", "none"]) == 0  # nor the one of the map's profile (ADR-0280)
    assert [c[-2:] for c in calls[1:]] == [["--floor-height-prior", "3.9"], ["--floor-height-prior", "none"]]
    with pytest.raises(SystemExit):
        cli.main(["fuse", "m", "--floor-height-prior", "tall"])


def test_corrupt_map_files_give_a_message_not_a_traceback(tmp_path, capsys) -> None:  # type: ignore[no-untyped-def]
    # Audit A6-06: a manifest that is not what the readers expect.
    from strataslam_tools import cli
    (tmp_path / "manifest.yaml").write_text("format_version: 1\nstrataslam_version: x\nfloors: [{id: zero, dir: floor_000}]\n")
    (tmp_path / "floor_000").mkdir()
    (tmp_path / "floor_000" / "keyframes.csv").write_text("id,stamp_ns\nnot,a,number\n")
    code = cli.main(["export", str(tmp_path)])
    assert code == 1
    assert "Traceback" not in capsys.readouterr().err
