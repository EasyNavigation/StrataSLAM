"""Reading the on-disk map format (docs/data_format.md) and its point clouds, without strataslam installed."""

from __future__ import annotations

import struct
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import NDArray

SUPPORTED_FORMAT_VERSION = 1
Array = NDArray[np.float64]


class MapFormatError(Exception):
    pass


def read_manifest(map_dir: str | Path) -> dict[str, Any]:
    path = Path(map_dir) / "manifest.yaml"
    if not path.exists():
        raise MapFormatError(f"{path}: missing (is this a complete map directory?)")
    try:
        m = yaml.safe_load(path.read_text())
    except (yaml.YAMLError, UnicodeDecodeError) as e:
        raise MapFormatError(f"{path}: not YAML ({str(e).splitlines()[0]})") from e
    if not isinstance(m, dict):
        raise MapFormatError(f"{path}: not a YAML map")
    if m.get("format_version") != SUPPORTED_FORMAT_VERSION:
        raise MapFormatError(
            f"unsupported map format version {m.get('format_version')} (supported: {SUPPORTED_FORMAT_VERSION})"
        )
    floors = m.get("floors")
    if not isinstance(floors, list) or not all(isinstance(f, dict) and isinstance(f.get("dir"), str) for f in floors):
        raise MapFormatError(f"{path}: floors must be a list, each with its dir (is the file whole?)")
    if m.get("floor_count", len(floors)) != len(floors):
        raise MapFormatError(f"{path}: {len(floors)} floors of {m['floor_count']}: it is cut short")
    return m


def cut_short(path: Path) -> bool:
    """Whether a `.pcd` or a payload (`.bin`) has fewer bytes than its header says, or no such header. The header alone
    is read: a map has thousands of them."""
    size = path.stat().st_size
    with open(path, "rb") as f:
        head = f.read(4096)
    try:
        if path.suffix == ".bin":  # magic, version, kind and the payload's size, then the payload
            return head[:4] != b"ESLM" or 20 + struct.unpack_from("<Q", head, 12)[0] != size
        end = head.index(b"DATA binary\n") + len(b"DATA binary\n")
        h = {ln.split()[0]: ln.split()[1:] for ln in head[:end].decode().splitlines() if ln and not ln.startswith("#")}
        counts = h.get("COUNT", ["1"] * len(h["SIZE"]))
        return size - end < int(h["POINTS"][0]) * sum(int(a) * int(b) for a, b in zip(h["SIZE"], counts))
    except (ValueError, KeyError, IndexError, struct.error):
        return True


def _finite(value: Any, count: int | None = None) -> bool:
    """Whether it is a finite number, or a list of `count` of them."""
    values = [value] if count is None else value
    if not isinstance(values, list) or (count is not None and len(values) != count):
        return False
    try:
        return all(not isinstance(v, bool) and bool(np.isfinite(float(v))) for v in values)
    except (TypeError, ValueError):
        return False


def _metadata_problems(path: Path) -> list[str]:
    """The numbers of a floor's `metadata.yaml`, of those it has, as the C++ reader takes them."""
    try:
        m = yaml.safe_load(path.read_text())
    except (yaml.YAMLError, UnicodeDecodeError) as e:
        return [f"{path}: not YAML ({str(e).splitlines()[0]})"]
    if not isinstance(m, dict):
        return [f"{path}: not a YAML map"]
    problems = []
    if not isinstance(m.get("floor_id"), int) or m["floor_id"] < 0:
        problems.append(f"{path}: floor_id must be a whole number, 0 or more")
    problems += [f"{path}: {k} must be three finite numbers"
                 for k in ("gravity", "ground_normal") if k in m and not _finite(m[k], 3)]
    problems += [f"{path}: {k} must be a finite number"
                 for k in ("reference_pressure_pa", "alignment_residual_rad", "altitude_m")
                 if m.get(k) is not None and not _finite(m[k])]
    p = m.get("placement")
    if p is not None and not (isinstance(p, dict) and _finite(p.get("theta")) and _finite(p.get("t"), 3)):
        problems.append(f"{path}: placement must be {{theta, t: [x, y, z]}}, finite")
    return problems


EDGE_TYPES = ("odometry", "bridge", "loop")


def _lost(d: Path, listed: dict[str, Any], rows: dict[str, int]) -> list[str]:
    """What the floor's entry in the manifest counts and the floor does not have (ADR-0284). `rows` of its files; the
    counts are not in a map written before."""
    have = dict(rows)
    for sub, ext in (("clouds", ".pcd"), ("depth_clouds", ".pcd"), ("visual", ".bin"), ("lidar", ".bin")):
        have[sub] = sum(1 for _ in (d / sub).glob(f"*{ext}"))
    have["floor_cloud"] = int((d / "floor_cloud.pcd").exists())
    return [
        f"{d}: the manifest lists {listed[what]} {what}, the map has {n}: it is not whole"
        for what, n in have.items()
        if what in listed and listed[what] != n
    ]


def _floor_problems(d: Path, entry: dict[str, Any]) -> list[str]:
    """A floor's files against each other, as the C++ reader checks them (ADR-0121): the counts its entry in the
    manifest lists, every keyframe once, finite, with a unit quaternion, and no cloud, payload or edge of a
    keyframe the floor does not have."""
    try:
        kf = read_keyframes(d)
    except ValueError as e:
        return [f"{d / 'keyframes.csv'}: {e}"]
    problems: list[str] = []
    listed = entry.get("keyframes")
    if listed is not None and listed != len(kf):
        problems.append(f"{d}: the manifest lists {listed} keyframes, keyframes.csv has {len(kf)}")
    if not np.isfinite(kf).all():
        problems.append(f"{d / 'keyframes.csv'}: a number that is not finite")
        return problems
    ids = kf[:, 0].astype(np.int64)
    uniq, counts = np.unique(ids, return_counts=True)
    for i in uniq[counts > 1]:
        problems.append(f"{d / 'keyframes.csv'}: keyframe {i} listed twice")
    for i in ids[np.abs(np.linalg.norm(kf[:, 6:10], axis=1) - 1.0) > 1e-6]:
        problems.append(f"{d / 'keyframes.csv'}: keyframe {i} has no unit quaternion")
    known = set(ids.tolist())
    for sub, ext in (("clouds", ".pcd"), ("depth_clouds", ".pcd"), ("visual", ".bin"), ("lidar", ".bin")):
        for p in sorted((d / sub).glob(f"*{ext}")):
            if not p.stem.isdigit() or int(p.stem) not in known:
                problems.append(f"{p}: keyframe {p.stem} is not in keyframes.csv")
            elif cut_short(p):
                problems.append(f"{p}: truncated or not a {ext} file")
    if (d / "floor_cloud.pcd").exists() and cut_short(d / "floor_cloud.pcd"):
        problems.append(f"{d / 'floor_cloud.pcd'}: truncated or not a .pcd file")
    try:
        edges = read_edges(d)
    except ValueError as e:
        return problems + [f"{d / 'edges.csv'}: {e}"]
    for kind in sorted({edge["type"] for edge in edges} - set(EDGE_TYPES)):
        problems.append(f"{d / 'edges.csv'}: \"{kind}\" is no type of edge ({', '.join(EDGE_TYPES)})")
    for edge in edges:
        for end in (edge["from"], edge["to"]):
            if end not in known:
                problems.append(f"{d / 'edges.csv'}: keyframe {end} is not in keyframes.csv")
        if not np.isfinite(edge["measurement"] + edge["information"]).all():
            problems.append(f"{d / 'edges.csv'}: a number that is not finite")
        if len(edge["information"]) != edge["info_dim"] * (edge["info_dim"] + 1) // 2:
            problems.append(f"{d / 'edges.csv'}: information size does not match info_dim")
    try:
        unreliable = read_unreliable(d)
    except ValueError as e:
        return problems + [f"{d / 'unreliable.csv'}: {e}"]
    for k in unreliable:
        if k not in known:
            problems.append(f"{d / 'unreliable.csv'}: keyframe {k} is not in keyframes.csv")
    try:
        rv = read_revisits(d)
    except ValueError as e:
        return problems + [f"{d / 'revisits.csv'}: {e}"]
    if not np.isfinite(rv).all():
        problems.append(f"{d / 'revisits.csv'}: a number that is not finite")
        return problems
    for a in rv[:, 1].astype(np.int64):
        if a not in known:
            problems.append(f"{d / 'revisits.csv'}: keyframe {a} is not in keyframes.csv")
    for a in rv[np.abs(np.linalg.norm(rv[:, 5:9], axis=1) - 1.0) > 1e-6, 1].astype(np.int64):
        problems.append(f"{d / 'revisits.csv'}: a revisit of keyframe {a} has no unit quaternion")
    try:
        gnss = read_gnss(d)
    except ValueError as e:
        return problems + [f"{d / 'gps.csv'}: {e}"]
    if gnss is not None:
        cols = [c for c in GNSS_COLUMNS if not c.startswith("residual")]
        if not all(np.isfinite(gnss[c]).all() for c in cols):
            problems.append(f"{d / 'gps.csv'}: a number that is not finite")
        for k in np.unique(gnss["keyframe"].astype(np.int64)):
            if k not in known:
                problems.append(f"{d / 'gps.csv'}: keyframe {k} is not in keyframes.csv")
    rows = {"edges": len(edges), "revisits": len(rv), "unreliable": len(unreliable)}
    rows["gps"] = 0 if gnss is None else len(gnss["keyframe"])
    return problems + _lost(d, entry, rows)


def _transition_problems(path: Path, keyframes: dict[int, set[int]], whole: bool, count: Any) -> list[str]:
    """`count` of them in the manifest (None in a map written before ADR-0284). `keyframes` of each floor, checked
    against if the floors are `whole`. A transition to a floor that is not in
    the map is right: one left without keyframes is not saved."""
    try:
        doc = yaml.safe_load(path.read_text())
    except (yaml.YAMLError, UnicodeDecodeError) as e:
        return [f"{path}: not YAML ({str(e).splitlines()[0]})"]
    listed = (doc or {}).get("transitions") if isinstance(doc or {}, dict) else doc
    if not isinstance(listed or [], list) or not all(isinstance(t, dict) for t in listed or []):
        return [f"{path}: transitions must be a list"]
    problems = []
    if count is not None and count != len(listed or []):
        problems.append(f"{path}: the manifest lists {count} transitions, the map has {len(listed or [])}: it is not whole")
    known = set().union(*keyframes.values())
    for t in listed or []:
        values = [t.get("delta_z")]
        for k in ("covariance", "relative", "at_from", "at_to"):  # at_*: ADR-0193
            values += t.get(k) or []
        if not all(v is None or _finite(v) for v in values):
            problems.append(f"{path}: a transition with a number that is not finite")
        for floor, keyframe in (("from", "kf_before"), ("to", "kf_after")):
            if whole and t.get(floor) in keyframes and keyframe in t and t[keyframe] not in known:
                problems.append(f"{path}: keyframe {t[keyframe]} is not in the map")
    return problems


def validate_map(map_dir: str | Path) -> list[str]:
    """Problems that make a map directory invalid (empty list = valid)."""
    problems: list[str] = []
    try:
        m = read_manifest(map_dir)
    except MapFormatError as e:
        return [str(e)]
    root = Path(map_dir)
    keyframes: dict[int, set[int]] = {}  # of each floor
    for f in m["floors"]:
        d = root / f["dir"]
        missing = [name for name in ("metadata.yaml", "keyframes.csv", "edges.csv") if not (d / name).exists()]
        problems += [f"{d / name}: missing" for name in missing]
        if missing:
            continue
        found = _metadata_problems(d / "metadata.yaml") + _floor_problems(d, f)
        problems += found
        if not found:
            floor_id = int(yaml.safe_load((d / "metadata.yaml").read_text())["floor_id"])
            if floor_id in keyframes:
                problems.append(f"{d}: floor id {floor_id} used twice")
            keyframes[floor_id] = set(read_keyframes(d)[:, 0].astype(np.int64).tolist())
    for name in ("profile.yaml", "transitions.yaml", *(("calibration.yaml",) if "calibration" in m else ()),
                 *(("georef.yaml",) if "georef" in m else ())):
        if not (root / name).exists():
            problems.append(f"{root / name}: missing")
    if (root / "transitions.yaml").exists():
        problems += _transition_problems(root / "transitions.yaml", keyframes, len(problems) == 0,
                                         m.get("transition_count"))
    return problems


def read_keyframes(floor_dir: str | Path) -> Array:
    """Columns: id, stamp_ns, session, x, y, z, qx, qy, qz, qw."""
    rows = np.loadtxt(Path(floor_dir) / "keyframes.csv", delimiter=",", skiprows=1, ndmin=2)
    return np.asarray(rows, dtype=np.float64).reshape(-1, 10)


def read_revisits(floor_dir: str | Path) -> Array:
    """Columns: stamp_ns, anchor, x, y, z, qx, qy, qz, qw: the scans where the map already had a keyframe, placed by
    the one they were anchored on (ADR-0135). Empty without `revisits.csv`."""
    path = Path(floor_dir) / "revisits.csv"
    if not path.exists():
        return np.zeros((0, 9))
    rows = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    return np.asarray(rows, dtype=np.float64).reshape(-1, 9)


GNSS_COLUMNS = (
    "stamp_ns", "latitude_deg", "longitude_deg", "altitude_m", "status", "cov_ee", "cov_en", "cov_eu", "cov_nn",
    "cov_nu", "cov_uu", "covariance_known", "antenna_x", "antenna_y", "antenna_z", "keyframe", "x", "y", "z",
    "residual_horizontal_m", "residual_vertical_m", "used",
)


def read_gnss(floor_dir: str | Path) -> dict[str, Array] | None:
    """The floor's GNSS fixes (`gps.csv`, ADR-0191), column by column (GNSS_COLUMNS): the fix as received, the
    keyframe nearest in time, the antenna's place in the floor frame (x, y, z), its residuals (NaN when the map is
    not georeferenced) and whether the georeference used it. None without `gps.csv`."""
    path = Path(floor_dir).expanduser() / "gps.csv"
    if not path.exists():
        return None
    lines = path.read_text().splitlines()
    if not lines or tuple(lines[0].split(",")) != GNSS_COLUMNS:
        raise ValueError("unexpected header")
    rows = [ln.split(",") for ln in lines[1:] if ln.strip()]
    if any(len(r) != len(GNSS_COLUMNS) for r in rows):
        raise ValueError(f"expected {len(GNSS_COLUMNS)} columns")
    table = np.array([[float(v) if v else np.nan for v in r] for r in rows], dtype=np.float64).reshape(-1, len(GNSS_COLUMNS))
    return {c: table[:, i] for i, c in enumerate(GNSS_COLUMNS)}


def read_georef(map_dir: str | Path) -> dict[str, Any] | None:
    """Where the map is on the Earth (`georef.yaml`, ADR-0191): `georeferenced`, and then `origin` (latitude_deg,
    longitude_deg, altitude_m on WGS84), `heading_deg` (the map's x axis, counterclockwise from east), `covariance`
    (16 numbers, of heading rad, east, north, up m), `sigma`, `utm`, `fixes`, `span_m`, `residuals`; else `reason`.
    None when the run had no GNSS fix."""
    path = Path(map_dir).expanduser() / "georef.yaml"
    if not path.exists():
        return None
    g = yaml.safe_load(path.read_text())
    if not isinstance(g, dict) or "georeferenced" not in g:
        raise MapFormatError(f"{path}: expected a map with georeferenced")
    return g


def map_to_enu(georef: dict[str, Any], points: Array) -> Array:
    """Map points (N x 3) to east, north, up (m) of the plane tangent at the map's origin."""
    h = np.radians(float(georef["heading_deg"]))
    c, s = np.cos(h), np.sin(h)
    p = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return np.column_stack([c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1], p[:, 2]])


def read_unreliable(floor_dir: str | Path) -> dict[int, str]:
    """The keyframes the odometry did not track well, and how: "degraded" or "lost" (ADR-0193). Empty without
    `unreliable.csv`."""
    path = Path(floor_dir) / "unreliable.csv"
    if not path.exists():
        return {}
    lines = path.read_text().splitlines()
    if not lines or lines[0] != "keyframe,state":
        raise ValueError("unexpected header")
    out: dict[int, str] = {}
    for line in lines[1:]:
        if not line:
            continue
        k, state = line.split(",")
        if state not in ("degraded", "lost"):
            raise ValueError(f'state "{state}" is neither degraded nor lost')
        if int(k) in out:
            raise ValueError(f"keyframe {k} listed twice")
        out[int(k)] = state
    return out


def read_trajectory(floor_dir: str | Path) -> Array:
    """The floor's whole trajectory in time order, columns stamp_ns, x, y, z, qx, qy, qz, qw: its keyframes and the
    route driven again, which added none (ADR-0135)."""
    kf = read_keyframes(floor_dir)
    rv = read_revisits(floor_dir)
    rows = np.vstack([np.column_stack([kf[:, 1], kf[:, 3:10]]), np.column_stack([rv[:, 0], rv[:, 2:9]])])
    return rows[np.argsort(rows[:, 0], kind="stable")]


def read_edges(floor_dir: str | Path) -> list[dict[str, Any]]:
    out = []
    for line in (Path(floor_dir) / "edges.csv").read_text().splitlines()[1:]:
        if not line.strip():
            continue
        typ, a, b, meas, dim, info = line.split(",")
        out.append({"type": typ, "from": int(a), "to": int(b), "measurement": [float(x) for x in meas.split(";") if x],
                    "info_dim": int(dim), "information": [float(x) for x in info.split(";") if x]})
    return out


def read_fused(map_dir: str | Path) -> dict[int, tuple[float, Array]]:
    """T_map_floor per floor as (theta, t), if the map was fused. A floor the fusion could not place (`placed: false`,
    ADR-0170) is left out."""
    path = Path(map_dir) / "fused" / "floor_transforms.yaml"
    if not path.exists():
        return {}
    doc = yaml.safe_load(path.read_text())
    return {int(f["floor"]): (float(f["theta"]), np.asarray(f["t"], dtype=np.float64)) for f in doc["floors"]
            if f.get("placed", True) is not False}


def read_placements(map_dir: str | Path) -> dict[int, tuple[float, Array]]:
    """T_map_floor per floor as (theta, t) where the odometry left it (`placement` in each floor's metadata.yaml).

    Floors without the field (maps written before it), with `placement: null` or with `placed: false` (the run did not
    place it: reached across a turn nothing measured, ADR-0170) are left out.
    """
    out: dict[int, tuple[float, Array]] = {}
    for f in read_manifest(map_dir)["floors"]:
        path = Path(map_dir) / f["dir"] / "metadata.yaml"
        meta = (yaml.safe_load(path.read_text()) or {}) if path.exists() else {}
        p = meta.get("placement") if meta.get("placed", True) is not False else None
        if p:
            out[int(f["id"])] = (float(p["theta"]), np.asarray(p["t"], dtype=np.float64))
    return out


def apply_pose4(theta: float, t: Array, pts: Array) -> Array:
    c, s = np.cos(theta), np.sin(theta)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    out: Array = pts @ R.T + t
    return out


# ------------------------------------------------------------------ point clouds

_PCD_TYPES = {("F", 4): "<f4", ("F", 8): "<f8", ("U", 1): "u1", ("U", 2): "<u2", ("U", 4): "<u4", ("U", 8): "<u8",
              ("I", 1): "i1", ("I", 2): "<i2", ("I", 4): "<i4", ("I", 8): "<i8"}


def read_pcd_fields(path: str | Path) -> dict[str, NDArray[np.generic]]:
    """Every field of a binary PCD by name: x, y, z, and rgb, intensity, floor, keyframe, seen, range (ADR-0193) or any other."""
    raw = Path(path).read_bytes()
    end = raw.index(b"DATA binary\n") + len(b"DATA binary\n")
    header = {h.split()[0]: h.split()[1:] for h in raw[:end].decode().splitlines() if h and not h.startswith("#")}
    n = int(header["POINTS"][0])
    names, sizes, types = header["FIELDS"], [int(x) for x in header["SIZE"]], header["TYPE"]
    counts = [int(x) for x in header.get("COUNT", ["1"] * len(names))]
    try:
        dtype = np.dtype([(name, _PCD_TYPES[(t, sz)], (c,) if c > 1 else ())
                          for name, sz, t, c in zip(names, sizes, types, counts)])
    except KeyError as e:
        raise MapFormatError(f"{path}: unsupported PCD field type {e}") from e
    buf = raw[end:end + n * dtype.itemsize]
    if len(buf) != n * dtype.itemsize:
        raise MapFormatError(f"{path}: truncated PCD data")
    arr = np.frombuffer(buf, dtype=dtype)
    return {name: np.array(arr[name]) for name in names}


def read_pcd(path: str | Path) -> tuple[Array, NDArray[np.uint8] | None]:
    f = read_pcd_fields(path)
    xyz = np.stack([f["x"], f["y"], f["z"]], axis=1).astype(np.float64).reshape(-1, 3)
    if "rgb" not in f:
        return xyz, None
    rgb = f["rgb"].view("<u4") if f["rgb"].dtype.kind == "f" else f["rgb"].astype(np.uint32)  # PCL packs it in a float
    colors = np.stack([(rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255], axis=1).astype(np.uint8)
    return xyz, colors


def read_ply(path: str | Path) -> tuple[Array, NDArray[np.uint8] | None]:
    raw = Path(path).read_bytes()
    end = raw.index(b"end_header\n") + len(b"end_header\n")
    header = raw[:end].decode().splitlines()
    n = int(next(h.split()[2] for h in header if h.startswith("element vertex")))
    has_rgb = any(h.startswith("property uchar red") for h in header)
    if has_rgb:
        arr = np.frombuffer(raw[end:end + n * 15], dtype=np.dtype([("xyz", "<f4", 3), ("rgb", "u1", 3)]))
        return arr["xyz"].astype(np.float64), np.array(arr["rgb"])
    xyz: Array = np.frombuffer(raw[end:end + n * 12], dtype="<f4").reshape(n, 3).astype(np.float64)
    return xyz, None


def write_pcd(path: str | Path, pts: Array, colors: NDArray[np.uint8] | None = None) -> None:
    n = len(pts)
    head = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
            + ("FIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\n" if colors is not None else "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n")
            + f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    if colors is None:
        body = pts.astype("<f4").tobytes()
    else:
        packed = (colors[:, 0].astype("<u4") << 16) | (colors[:, 1].astype("<u4") << 8) | colors[:, 2].astype("<u4")
        arr = np.empty(n, dtype=np.dtype([("xyz", "<f4", 3), ("rgb", "<u4")]))
        arr["xyz"], arr["rgb"] = pts.astype("<f4"), packed
        body = arr.tobytes()
    Path(path).write_bytes(head.encode() + body)


def write_ply(path: str | Path, pts: Array, colors: NDArray[np.uint8] | None = None) -> None:
    n = len(pts)
    head = ("ply\nformat binary_little_endian 1.0\n" + f"element vertex {n}\nproperty float x\nproperty float y\nproperty float z\n"
            + ("property uchar red\nproperty uchar green\nproperty uchar blue\n" if colors is not None else "") + "end_header\n")
    if colors is None:
        body = pts.astype("<f4").tobytes()
    else:
        arr = np.empty(n, dtype=np.dtype([("xyz", "<f4", 3), ("rgb", "u1", 3)]))
        arr["xyz"], arr["rgb"] = pts.astype("<f4"), colors
        body = arr.tobytes()
    Path(path).write_bytes(head.encode() + body)


