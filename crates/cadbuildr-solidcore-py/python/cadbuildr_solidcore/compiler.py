"""Foundation design -> Solid Core geometry -> file, mirroring castiron's API.

Output is content-addressed by the DAG hash, as in castiron::

    <out_dir>/<dag_hash[:16]>/<part_name>.<ext>
    <out_dir>/<dag_hash[:16]>/manifest.json
"""

from __future__ import annotations

import hashlib
import json
import struct
from array import array
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from . import _native

FORMATS = {"stl", "step", "json", "sc"}

#: Mesh chord tolerance in mm: the largest gap between a facet and the exact surface.
DISPLAY_CHORD_MM = 0.1


@dataclass
class BuildManifest:
    root_type: str
    dag_hash: str
    format: str
    out_dir: str
    parts: list[dict[str, Any]] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    unsupported: list[str] = field(default_factory=list)

    @property
    def files(self) -> list[str]:
        return [p["file"] for p in self.parts]


class NothingToBuildError(ValueError):
    pass


def _to_dag_dict(obj: Any) -> dict[str, Any]:
    if isinstance(obj, dict) and "DAG" in obj:
        return obj
    from cadbuildr.foundation.dag_utils import show_dag

    return show_dag(obj)


def _dag_json(obj: Any) -> tuple[dict[str, Any], str]:
    d = _to_dag_dict(obj)
    # the adapter reads the whole CompilerInputDAG: DAG, rootNodeId, serializableNodes
    return d, json.dumps(d)


def _dag_hash(dag_dict: dict[str, Any]) -> str:
    canonical = json.dumps(dag_dict, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(canonical.encode()).hexdigest()


def _root_type(dag_dict: dict[str, Any]) -> str:
    root = str(dag_dict.get("rootNodeId", dag_dict.get("root_id")))
    type_id = dag_dict.get("DAG", {}).get(root, {}).get("type")
    names = {v: k for k, v in dag_dict.get("serializableNodes", {}).items()}
    return names.get(type_id, "?")


def _mesh(part: dict[str, Any]) -> dict[str, Any]:
    v = array("f")
    v.frombytes(part["vertices"])
    t = array("I")
    t.frombytes(part["triangles"])
    return {"name": part["name"], "vertices": v.tolist(), "triangles": t.tolist(), "volume": part["volume"]}


def _stl(part: dict[str, Any], name: str) -> bytes:
    v = array("f")
    v.frombytes(part["vertices"])
    t = array("I")
    t.frombytes(part["triangles"])
    n = len(t) // 3
    out = bytearray(name.encode()[:80].ljust(80, b"\0"))
    out += struct.pack("<I", n)
    for i in range(n):
        a, b, c = (t[3 * i + k] for k in range(3))
        p = [v[3 * j: 3 * j + 3] for j in (a, b, c)]
        u = [p[1][k] - p[0][k] for k in range(3)]
        w = [p[2][k] - p[0][k] for k in range(3)]
        nx, ny, nz = u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]
        ln = (nx * nx + ny * ny + nz * nz) ** 0.5 or 1.0
        out += struct.pack("<12fH", nx / ln, ny / ln, nz / ln, *p[0], *p[1], *p[2], 0)
    return bytes(out)


def compile_meshes(obj: Any, chord: float = DISPLAY_CHORD_MM) -> list[dict[str, Any]]:
    """Compile a foundation part/assembly (or DAG dict) to in-memory meshes.

    One dict per part with flat ``vertices`` / ``triangles`` lists and the exact
    B-rep ``volume`` (mm^3), the same shape castiron returns.
    """
    _, js = _dag_json(obj)
    res = _native.compile_dag(js, chord)
    if not res["parts"]:
        raise NothingToBuildError("design produced no solid geometry: " + "; ".join(res["errors"] + res["unsupported"]))
    return [_mesh(p) for p in res["parts"]]


def compile(
    obj: Any,
    format: str = "stl",
    out_dir: str = ".cadbuildr/build",
    name: str | None = None,
    chord: float = DISPLAY_CHORD_MM,
) -> BuildManifest:
    """Compile a foundation part/assembly (or DAG dict) to files via Solid Core.

    Args:
        obj: a foundation ``Part``/``Assembly``, or a serialized DAG dict as
            produced by ``foundation.dag_utils.show_dag``.
        format: ``"stl"`` (one per part), ``"json"`` (one mesh per part),
            ``"step"`` (one exact B-rep file for all parts) or ``"sc"`` (one
            SolidCraft design file holding all parts).
        out_dir: base directory; results go under ``<out_dir>/<hash[:16]>/``.
        name: file name for the single-file formats, or the single part.
        chord: mesh chord tolerance in mm for ``stl`` and ``json``.
    """
    if format not in FORMATS:
        raise ValueError(f"unknown format {format!r}; expected one of {sorted(FORMATS)}")
    dag_dict, js = _dag_json(obj)
    dag_hash = _dag_hash(dag_dict)
    base = Path(out_dir) / dag_hash[:16]
    base.mkdir(parents=True, exist_ok=True)
    manifest = BuildManifest(root_type=_root_type(dag_dict), dag_hash=dag_hash, format=format, out_dir=str(base))

    res = _native.compile_dag(js, chord)
    manifest.errors, manifest.unsupported = list(res["errors"]), list(res["unsupported"])
    parts = res["parts"]
    if not parts:
        raise NothingToBuildError("design produced no solid geometry: " + "; ".join(manifest.errors + manifest.unsupported))

    if format in ("step", "sc"):
        fname = name or (parts[0]["name"] if len(parts) == 1 else "design")
        fp = base / f"{fname}.{format}"
        if format == "step":
            fp.write_text(_native.dag_to_step(js, fname))
        else:
            fp.write_bytes(_native.dag_to_sc(js, fname))
        manifest.parts.append({"name": fname, "file": str(fp), "volume": sum(p["volume"] for p in parts)})
    else:
        single = len(parts) == 1
        used: dict[str, int] = {}
        for i, part in enumerate(parts):
            pname = (name if single and name else part["name"]) or f"part_{i}"
            if pname in used:
                used[pname] += 1
                pname = f"{pname}_{used[pname]}"
            else:
                used[pname] = 0
            fp = base / f"{pname}.{format}"
            if format == "stl":
                fp.write_bytes(_stl(part, pname))
            else:
                fp.write_text(json.dumps(_mesh(part)))
            manifest.parts.append({"name": pname, "file": str(fp), "volume": part["volume"]})

    (base / "manifest.json").write_text(json.dumps(asdict(manifest), indent=2))
    return manifest


def write_sc(obj: Any, path: str | Path, name: str | None = None) -> Path:
    """Write a foundation design as a SolidCraft ``.sc`` file.

    The parts go in as one STEP import feature holding their exact B-rep bodies:
    the file opens in SolidCraft with the right geometry, but the CADbuildr
    parameters and features are not editable there.
    """
    path = Path(path)
    _, js = _dag_json(obj)
    path.write_bytes(_native.dag_to_sc(js, name or path.stem))
    return path


def read_sc(path: str | Path, chord: float = DISPLAY_CHORD_MM) -> list[dict[str, Any]]:
    """Open a SolidCraft design (``.sc`` container or JSON design), evaluate its
    timeline with Solid Core, and return each body as a mesh dict.

    Features that fail to evaluate are skipped; ``read_sc_report`` lists them.
    """
    return [_mesh(p) for p in read_sc_report(path, chord)["parts"]]


def read_sc_report(path: str | Path, chord: float = DISPLAY_CHORD_MM) -> dict[str, Any]:
    """Like :func:`read_sc`, but returns ``{"parts": [...raw...], "errors": [...]}``."""
    return _native.read_sc(Path(path).read_bytes(), chord)


def sc_to_step(path: str | Path, out: str | Path | None = None) -> Path:
    """Convert a SolidCraft design to STEP (its evaluated bodies, exact B-rep)."""
    path = Path(path)
    out = Path(out) if out else path.with_suffix(".step")
    out.write_text(_native.sc_to_step(path.read_bytes(), path.stem))
    return out
