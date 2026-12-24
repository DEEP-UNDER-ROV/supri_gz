"""SDF schema, physics/inertia sanity, and headless Gazebo smoke tests.

Validates generated offline training worlds (ship_model='local') across key
level/scale/terrain/tether/depth_fog combinations using XML physics checks,
``gz sdf -k``, and a short CPU-only ``gz sim -s -r --iterations 10`` smoke test.
"""
from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = PKG_ROOT / "scripts"
MODELS_DIR = PKG_ROOT / "models"

if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import generate_training_world as gtw  # noqa: E402
from rov_sim_training.training_config import (  # noqa: E402
    SEABED_Z,
    TETHER_LINKS_MAX,
    TETHER_LINKS_MIN,
    resolve_training_config,
)

WORLD_MATRIX = [
    (1, "mini", "flat", "gentle", False, "uniform", False),
    (2, "mini", "contour", "aggressive", False, "uniform", True),
    (3, "mini", "contour", "gentle", True, "uniform", False),
    (3, "big", "contour", "aggressive", True, "graded", False),
    (4, "mini", "contour", "aggressive", True, "uniform", True),
    (4, "big", "contour", "aggressive", True, "graded", False),
]


def _gz_env(out_dir: Path, plugin_dir: Path | None = None) -> dict[str, str]:
    env = dict(os.environ)
    res_entries = [str(out_dir), str(MODELS_DIR), str(MODELS_DIR / "training")]
    for key in ("SDF_PATH", "GZ_SIM_RESOURCE_PATH"):
        existing = env.get(key, "")
        env[key] = ":".join(res_entries + ([existing] if existing else []))
    gz_cfg = env.get("GZ_CONFIG_PATH", "")
    env["GZ_CONFIG_PATH"] = f"/usr/share/gz:{gz_cfg}" if gz_cfg else "/usr/share/gz"
    if plugin_dir is not None:
        existing_plugins = env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
        env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = (
            f"{plugin_dir}:{existing_plugins}" if existing_plugins else str(plugin_dir)
        )
    return env


def _parse_floats(elem: ET.Element, label: str) -> list[float]:
    assert elem.text is not None, f"empty <{elem.tag}> at {label}"
    vals = [float(tok) for tok in elem.text.split()]
    for v in vals:
        assert math.isfinite(v), f"non-finite value {v!r} in <{elem.tag}> at {label}"
    return vals


def _check_xml_physics(xml_path: Path) -> ET.Element:
    text = xml_path.read_text(encoding="utf-8")
    assert "fuel.gazebosim.org" not in text, f"Fuel URI leaked into {xml_path.name}"

    root = ET.fromstring(text)

    # Check numeric tags are finite
    for tag in ("pose", "size", "radius", "length", "mass"):
        for elem in root.iter(tag):
            if elem.text and elem.text.strip():
                _parse_floats(elem, f"{xml_path.name}/{tag}")

    # Check inertial tensors: positive mass, SPD inertia, triangle inequality
    for inertial in root.iter("inertial"):
        mass_el = inertial.find("mass")
        if mass_el is not None:
            mass = _parse_floats(mass_el, f"{xml_path.name}/mass")[0]
            assert mass > 0.0, f"non-positive mass {mass} in {xml_path.name}"
        inertia_el = inertial.find("inertia")
        if inertia_el is not None:
            def _val(name: str, default: float = 0.0, _el: ET.Element = inertia_el) -> float:
                child = _el.find(name)
                if child is None or not child.text:
                    return default
                return _parse_floats(child, f"{xml_path.name}/inertia/{name}")[0]

            ixx, iyy, izz = _val("ixx"), _val("iyy"), _val("izz")
            ixy, ixz, iyz = _val("ixy"), _val("ixz"), _val("iyz")
            mat = np.array(
                [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]],
                dtype=np.float64,
            )
            eigs = np.linalg.eigvalsh(mat)
            assert np.all(eigs > 0.0), (
                f"non-SPD inertia eigenvalues {eigs.tolist()} in {xml_path.name}"
            )
            assert eigs[0] + eigs[1] >= eigs[2] - 1e-9, (
                f"inertia triangle inequality violated {eigs.tolist()} in {xml_path.name}"
            )

    # Check primitive geometries have strictly positive dimensions
    for box in root.iter("box"):
        size_el = box.find("size")
        if size_el is not None:
            dims = _parse_floats(size_el, f"{xml_path.name}/box/size")
            assert len(dims) == 3 and all(d > 0.0 for d in dims), (
                f"invalid box size {dims} in {xml_path.name}"
            )
    for prim in ("cylinder", "capsule"):
        for geom in root.iter(prim):
            r_el, l_el = geom.find("radius"), geom.find("length")
            if r_el is not None:
                assert _parse_floats(r_el, f"{xml_path.name}/{prim}/radius")[0] > 0.0
            if l_el is not None:
                assert _parse_floats(l_el, f"{xml_path.name}/{prim}/length")[0] > 0.0
    for sphere in root.iter("sphere"):
        r_el = sphere.find("radius")
        if r_el is not None:
            assert _parse_floats(r_el, f"{xml_path.name}/sphere/radius")[0] > 0.0

    # Check joints have parent/child and valid limits
    for joint in root.iter("joint"):
        jname = joint.attrib.get("name", "<unnamed>")
        parent = joint.find("parent")
        child = joint.find("child")
        assert parent is not None and (parent.text or "").strip(), (
            f"joint {jname} missing parent in {xml_path.name}"
        )
        assert child is not None and (child.text or "").strip(), (
            f"joint {jname} missing child in {xml_path.name}"
        )
        for limit in joint.findall(".//limit"):
            lo_el, hi_el = limit.find("lower"), limit.find("upper")
            if lo_el is not None and hi_el is not None and lo_el.text and hi_el.text:
                lo = _parse_floats(lo_el, f"{xml_path.name}/{jname}/lower")[0]
                hi = _parse_floats(hi_el, f"{xml_path.name}/{jname}/upper")[0]
                assert lo <= hi, f"joint {jname} lower={lo} > upper={hi}"

    return root


def _check_tether_bounds(world_root: ET.Element, expected_lengths: list[float], total_len: float) -> None:
    tether = world_root.find(".//model[@name='rov_tether']")
    assert tether is not None, "expected nested rov_tether model when use_tether=True"
    tether_pose_el = tether.find("pose")
    tether_z_off = _parse_floats(tether_pose_el, "rov_tether/pose")[2] if tether_pose_el is not None else 0.0

    parent_model = None
    for m in world_root.findall("./world/model"):
        if m.find("./model[@name='rov_tether']") is not None:
            parent_model = m
            break
    parent_z = 0.0
    if parent_model is not None:
        pp = parent_model.find("pose")
        if pp is not None:
            parent_z = _parse_floats(pp, "parent/pose")[2]

    links = tether.findall("link")
    assert TETHER_LINKS_MIN <= len(links) <= TETHER_LINKS_MAX
    assert len(links) == len(expected_lengths)

    cap_sum = 0.0
    for link in links:
        l_pose_el = link.find("pose")
        l_z = _parse_floats(l_pose_el, f"{link.attrib.get('name')}/pose")[2] if l_pose_el is not None else 0.0
        world_z = parent_z + tether_z_off + l_z
        assert SEABED_Z - 1.0 <= world_z < 0.0, (
            f"tether link {link.attrib.get('name')} world_z={world_z} out of bounds"
        )
        cap_len_el = link.find("./collision/geometry/capsule/length")
        cap_rad_el = link.find("./collision/geometry/capsule/radius")
        assert cap_len_el is not None and cap_rad_el is not None
        cap_len = _parse_floats(cap_len_el, "tether/capsule/length")[0]
        cap_rad = _parse_floats(cap_rad_el, "tether/capsule/radius")[0]
        # Total physical extent of a capsule is cylinder length + two hemispherical caps.
        cap_sum += cap_len + 2.0 * cap_rad

    assert math.isclose(cap_sum, total_len, rel_tol=0.01), (
        f"tether capsule length sum {cap_sum:.3f} != expected {total_len:.3f}"
    )


@pytest.mark.parametrize(
    "level,scale,terrain,terrain_intensity,use_tether,tether_mode,depth_fog",
    WORLD_MATRIX,
    ids=[
        f"L{lv}-{sc}-{ter}-{ti}-tether{int(ut)}-{tm}-fog{int(df)}"
        for lv, sc, ter, ti, ut, tm, df in WORLD_MATRIX
    ],
)
def test_world_xml_and_physics_sanity(
    tmp_path: Path,
    level: int,
    scale: str,
    terrain: str,
    terrain_intensity: str,
    use_tether: bool,
    tether_mode: str,
    depth_fog: bool,
) -> None:
    cfg = resolve_training_config(
        level=level,
        scale=scale,
        ship_model="local",
        terrain=terrain,
        terrain_intensity=terrain_intensity,
        use_tether=use_tether,
        tether_mode=tether_mode,
        depth_fog=depth_fog,
    )
    bundle = gtw.generate_world_bundle(cfg, out_dir=tmp_path, models_root=MODELS_DIR)
    world_root = _check_xml_physics(Path(bundle["world"]))
    _check_xml_physics(Path(bundle["rov_model_dir"]) / "model.sdf")

    if use_tether:
        _check_tether_bounds(world_root, cfg.tether_segments, cfg.tether_length)


@pytest.mark.sdf
@pytest.mark.parametrize(
    "level,scale,terrain,terrain_intensity,use_tether,tether_mode,depth_fog",
    WORLD_MATRIX,
    ids=[
        f"L{lv}-{sc}-{ter}-{ti}-tether{int(ut)}-{tm}-fog{int(df)}"
        for lv, sc, ter, ti, ut, tm, df in WORLD_MATRIX
    ],
)
def test_world_gz_sdf_check(
    tmp_path: Path,
    level: int,
    scale: str,
    terrain: str,
    terrain_intensity: str,
    use_tether: bool,
    tether_mode: str,
    depth_fog: bool,
) -> None:
    if shutil.which("gz") is None:
        pytest.skip("gz CLI not installed")

    cfg = resolve_training_config(
        level=level,
        scale=scale,
        ship_model="local",
        terrain=terrain,
        terrain_intensity=terrain_intensity,
        use_tether=use_tether,
        tether_mode=tether_mode,
        depth_fog=depth_fog,
    )
    bundle = gtw.generate_world_bundle(cfg, out_dir=tmp_path, models_root=MODELS_DIR)
    env = _gz_env(tmp_path)
    proc = subprocess.run(
        ["gz", "sdf", "-k", str(bundle["world"])],
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert proc.returncode == 0, f"gz sdf -k failed:\nstdout={proc.stdout}\nstderr={proc.stderr}"
    assert "Valid." in proc.stdout, f"unexpected gz sdf -k output: {proc.stdout!r}"


@pytest.mark.slow
def test_headless_gz_physics_smoke(tmp_path: Path) -> None:
    if shutil.which("gz") is None:
        pytest.skip("gz CLI not installed")

    plugin_path = PKG_ROOT / "install" / "rov_sim" / "lib" / "rov_sim" / "libArduPilotPlugin.so"
    if not plugin_path.is_file():
        pytest.skip(f"libArduPilotPlugin.so not built at {plugin_path}")

    cfg = resolve_training_config(
        level=3,
        scale="mini",
        ship_model="local",
        terrain="contour",
        use_tether=True,
    )
    bundle = gtw.generate_world_bundle(cfg, out_dir=tmp_path, models_root=MODELS_DIR)
    env = _gz_env(tmp_path, plugin_dir=plugin_path.parent)

    proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", "-v4", "--iterations", "10", str(bundle["world"])],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        stdout, stderr = proc.communicate(timeout=30)
    except subprocess.TimeoutExpired:
        proc.kill()
        stdout, stderr = proc.communicate()
        pytest.fail(f"headless gz sim timed out:\nstdout={stdout[-1000:]}\nstderr={stderr[-1000:]}")
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=5)

    combined = f"{stdout}\n{stderr}"
    err_lines = [line for line in combined.splitlines() if "[Err]" in line]
    assert proc.returncode == 0, f"gz sim rc={proc.returncode}\n{combined[-2000:]}"
    assert not err_lines, "gz sim emitted [Err] lines:\n" + "\n".join(err_lines[:20])
