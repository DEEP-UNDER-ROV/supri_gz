"""Property-based and stateful tests using Hypothesis.

Exercises pure-Python invariants across the pilot grader state machine,
2D geometry/angle-wrap helpers, tether segment solver, and video effects.
Zero ROS or Gazebo dependencies.
"""
from __future__ import annotations

import math
import warnings
from typing import Any, Optional

import numpy as np
from hypothesis import given, settings
from hypothesis import strategies as st
from hypothesis.stateful import RuleBasedStateMachine, initialize, invariant, rule

from rov_sim_training.grader_core import PilotGrader, _wrap_angle
from rov_sim_training.training_config import (
    SEABED_Z,
    TETHER_LINKS_MAX,
    TETHER_LINKS_MIN,
    VISIBILITY_PRESETS,
    compute_tether_segments,
    point_to_obb_distance_2d,
    point_to_polyline_distance_2d,
    resolve_training_config,
)
from rov_sim_training.video_effects import (
    apply_beer_lambert_fog,
    apply_sediment_brownout,
    draw_scoring_hud,
)


def _meta_for(
    level: int,
    scale: str,
    use_tether: bool,
    sediment_plume: bool,
    sediment_mode: str,
) -> dict[str, Any]:
    cfg = resolve_training_config(
        level=level,
        scale=scale,
        use_tether=use_tether,
        sediment_plume=sediment_plume,
        sediment_mode=sediment_mode,
        ship_model="local",
        terrain="contour",
    )
    ship_obb = list(cfg.ship_obb) if cfg.ship_obb is not None else None
    ship_center = (
        [cfg.ship_obb[0], cfg.ship_obb[1]] if cfg.ship_obb is not None else None
    )
    clump_pos = list(cfg.clump_pose[:3]) if cfg.clump_pose is not None else None
    return {
        "level": cfg.level,
        "level_name": cfg.level_name,
        "scale": cfg.scale,
        "visibility": cfg.visibility,
        "current_speed": cfg.current_speed,
        "current_dir": cfg.current_dir,
        "use_tether": cfg.use_tether,
        "spawn_pos": list(cfg.spawn_pos),
        "seabed_z": SEABED_Z,
        "gates": cfg.gates,
        "cable_waypoints": [list(p) for p in cfg.cable_waypoints],
        "ship_obb": ship_obb,
        "ship_center": ship_center,
        "clump_pos": clump_pos,
        "tether_length": cfg.tether_length,
        "par_time_s": cfg.par_time_s,
        "max_time_s": cfg.max_time_s,
        "max_hits": 5,
        "sediment_plume": cfg.sediment_plume,
        "sediment_mode": cfg.sediment_mode,
    }


_COLLIDERS = [
    "rov_tether::link_0::collision",
    "udin_rov_pilot::base_link::hull_col",
    "subsea_cable::link::col",
    "rock_cluster_1::link::col",
    "sunken_ship::hull::col",
    "sand_heightmap::link::seafloor_collision",
    "mystery_buoy::link::col",
]


class GraderStateMachine(RuleBasedStateMachine):
    """Stateful fuzzing of PilotGrader transitions, scoring, silt, and latching."""

    def __init__(self) -> None:
        super().__init__()
        self.grader: Optional[PilotGrader] = None
        self.t = 0.0
        self.last_status: Optional[dict[str, Any]] = None
        self.terminal_snapshot: Optional[tuple[str, int, str, int, int]] = None

    @initialize(
        level=st.integers(min_value=1, max_value=4),
        scale=st.sampled_from(["mini", "big"]),
        use_tether=st.booleans(),
        sediment_plume=st.booleans(),
        sediment_mode=st.sampled_from(["hybrid", "3d", "2d"]),
    )
    def setup_grader(
        self,
        level: int,
        scale: str,
        use_tether: bool,
        sediment_plume: bool,
        sediment_mode: str,
    ) -> None:
        meta = _meta_for(level, scale, use_tether, sediment_plume, sediment_mode)
        self.grader = PilotGrader(meta, grading_enabled=True)
        self.t = 0.0
        self.last_status = self.grader.status_dict()
        self.terminal_snapshot = None

    @rule(
        dt=st.one_of(
            st.just(0.0),
            st.floats(min_value=0.01, max_value=2.0, allow_nan=False, allow_infinity=False),
            st.floats(min_value=5.0, max_value=60.0, allow_nan=False, allow_infinity=False),
        ),
        x=st.floats(min_value=-5.0, max_value=60.0, allow_nan=False, allow_infinity=False),
        y=st.floats(min_value=-20.0, max_value=20.0, allow_nan=False, allow_infinity=False),
        z=st.floats(min_value=SEABED_Z, max_value=-0.5, allow_nan=False, allow_infinity=False),
        yaw=st.floats(
            min_value=-3.0 * math.pi,
            max_value=3.0 * math.pi,
            allow_nan=False,
            allow_infinity=False,
        ),
        vx=st.floats(min_value=-2.0, max_value=2.0, allow_nan=False, allow_infinity=False),
        vy=st.floats(min_value=-2.0, max_value=2.0, allow_nan=False, allow_infinity=False),
        vz=st.floats(min_value=-1.0, max_value=1.0, allow_nan=False, allow_infinity=False),
        altitude=st.one_of(
            st.none(),
            st.just(float("nan")),
            st.floats(min_value=-1.0, max_value=60.0, allow_nan=False, allow_infinity=False),
        ),
    )
    def step_rov(
        self,
        dt: float,
        x: float,
        y: float,
        z: float,
        yaw: float,
        vx: float,
        vy: float,
        vz: float,
        altitude: Optional[float],
    ) -> None:
        assert self.grader is not None
        self.t += dt
        status, _alerts = self.grader.step(self.t, x, y, z, yaw, vx, vy, vz, altitude)
        self.last_status = status

    @rule(
        dt=st.floats(min_value=0.0, max_value=2.5, allow_nan=False, allow_infinity=False),
        collider=st.sampled_from(_COLLIDERS),
    )
    def hit_collider(self, dt: float, collider: str) -> None:
        assert self.grader is not None
        self.t += dt
        self.grader.record_contact(self.t, collider)
        self.last_status = self.grader.status_dict()

    @invariant()
    def verify_grader_invariants(self) -> None:
        if self.grader is None or self.last_status is None:
            return
        g = self.grader
        st_d = g.status_dict()

        for key in (
            "score",
            "hits",
            "gates_cleared",
            "cable_err_m",
            "orbit_pct",
            "standoff_m",
            "net_turns",
            "silt_level",
            "elapsed_s",
        ):
            assert math.isfinite(float(st_d[key])), f"non-finite {key}: {st_d[key]!r}"

        score = int(st_d["score"])
        grade = str(st_d["grade"])
        assert 0 <= score <= 100
        assert grade in ("A", "B", "C", "FAIL", "--")
        if g.state == "FAILED":
            assert grade == "FAIL"
        elif g.state == "PASSED":
            assert score >= 60
            assert grade in ("A", "B", "C")

        assert 0.0 <= g.silt_level <= g.peak_silt_level <= 1.0
        assert 0 <= g.gates_cleared <= len(g.gates)
        assert g.elapsed_s >= 0.0
        assert sum(g.hits_by_category.values()) == g.hits == len(g.hit_events)
        assert abs(g.net_turns) <= g.max_abs_turns + 1e-9

        snap = (g.state, score, grade, g.hits, g.gates_cleared)
        if self.terminal_snapshot is None:
            if g.state in ("PASSED", "FAILED"):
                self.terminal_snapshot = snap
        else:
            assert snap == self.terminal_snapshot, (
                f"terminal state mutated: {self.terminal_snapshot} -> {snap}"
            )


TestGraderStateMachine = GraderStateMachine.TestCase
TestGraderStateMachine.settings = settings(
    max_examples=40, stateful_step_count=25, deadline=None
)


# --------------------------------------------------------------------------
# Geometry & angle-wrap properties
# --------------------------------------------------------------------------
@settings(max_examples=60, deadline=None)
@given(a=st.floats(min_value=-1e4, max_value=1e4, allow_nan=False, allow_infinity=False))
def test_wrap_angle_bounds_periodicity_idempotence(a: float) -> None:
    w = _wrap_angle(a)
    assert -math.pi <= w <= math.pi
    assert _wrap_angle(w) == _wrap_angle(a) or math.isclose(_wrap_angle(w), w, abs_tol=1e-12)
    w_shifted = _wrap_angle(a + 2.0 * math.pi)
    # Handle branch cut at -pi / +pi where sin is ~0 and cos is ~-1.
    assert math.isclose(math.sin(w), math.sin(w_shifted), abs_tol=1e-9)
    assert math.isclose(math.cos(w), math.cos(w_shifted), abs_tol=1e-9)


@settings(max_examples=60, deadline=None)
@given(
    px=st.floats(min_value=-50.0, max_value=50.0, allow_nan=False, allow_infinity=False),
    py=st.floats(min_value=-50.0, max_value=50.0, allow_nan=False, allow_infinity=False),
    dx=st.floats(min_value=-20.0, max_value=20.0, allow_nan=False, allow_infinity=False),
    dy=st.floats(min_value=-20.0, max_value=20.0, allow_nan=False, allow_infinity=False),
    cx=st.floats(min_value=-30.0, max_value=30.0, allow_nan=False, allow_infinity=False),
    cy=st.floats(min_value=-30.0, max_value=30.0, allow_nan=False, allow_infinity=False),
    half_len=st.floats(min_value=0.01, max_value=20.0, allow_nan=False, allow_infinity=False),
    half_wid=st.floats(min_value=0.01, max_value=20.0, allow_nan=False, allow_infinity=False),
    yaw=st.floats(min_value=-math.pi, max_value=math.pi, allow_nan=False, allow_infinity=False),
    shift_x=st.floats(min_value=-20.0, max_value=20.0, allow_nan=False, allow_infinity=False),
    shift_y=st.floats(min_value=-20.0, max_value=20.0, allow_nan=False, allow_infinity=False),
    rot=st.floats(min_value=-math.pi, max_value=math.pi, allow_nan=False, allow_infinity=False),
)
def test_obb_distance_invariants(
    px: float,
    py: float,
    dx: float,
    dy: float,
    cx: float,
    cy: float,
    half_len: float,
    half_wid: float,
    yaw: float,
    shift_x: float,
    shift_y: float,
    rot: float,
) -> None:
    d1 = point_to_obb_distance_2d(px, py, cx, cy, half_len, half_wid, yaw)
    d2 = point_to_obb_distance_2d(px + dx, py + dy, cx, cy, half_len, half_wid, yaw)
    assert math.isfinite(d1) and d1 >= 0.0
    assert point_to_obb_distance_2d(cx, cy, cx, cy, half_len, half_wid, yaw) == 0.0
    # 1-Lipschitz
    assert abs(d1 - d2) <= math.hypot(dx, dy) + 1e-9

    # Rigid-body invariance (translate + rotate both point and box)
    c, s = math.cos(rot), math.sin(rot)
    rpx = c * px - s * py + shift_x
    rpy = s * px + c * py + shift_y
    rcx = c * cx - s * cy + shift_x
    rcy = s * cx + c * cy + shift_y
    d_rigid = point_to_obb_distance_2d(rpx, rpy, rcx, rcy, half_len, half_wid, yaw + rot)
    assert math.isclose(d1, d_rigid, rel_tol=1e-9, abs_tol=1e-9)


@settings(max_examples=60, deadline=None)
@given(
    px=st.floats(min_value=-50.0, max_value=50.0, allow_nan=False, allow_infinity=False),
    py=st.floats(min_value=-50.0, max_value=50.0, allow_nan=False, allow_infinity=False),
    dx=st.floats(min_value=-20.0, max_value=20.0, allow_nan=False, allow_infinity=False),
    dy=st.floats(min_value=-20.0, max_value=20.0, allow_nan=False, allow_infinity=False),
    pts=st.lists(
        st.tuples(
            st.floats(min_value=-40.0, max_value=40.0, allow_nan=False, allow_infinity=False),
            st.floats(min_value=-40.0, max_value=40.0, allow_nan=False, allow_infinity=False),
        ),
        min_size=1,
        max_size=10,
    ),
)
def test_polyline_distance_invariants(
    px: float,
    py: float,
    dx: float,
    dy: float,
    pts: list[tuple[float, float]],
) -> None:
    d1 = point_to_polyline_distance_2d(px, py, pts)
    d2 = point_to_polyline_distance_2d(px + dx, py + dy, pts)
    assert math.isfinite(d1) and d1 >= 0.0
    assert abs(d1 - d2) <= math.hypot(dx, dy) + 1e-9

    min_v = min(math.hypot(px - vx, py - vy) for vx, vy in pts)
    assert d1 <= min_v + 1e-9

    d_rev = point_to_polyline_distance_2d(px, py, list(reversed(pts)))
    assert math.isclose(d1, d_rev, rel_tol=1e-9, abs_tol=1e-9)

    vx, vy = pts[0]
    assert point_to_polyline_distance_2d(vx, vy, pts) == 0.0


# --------------------------------------------------------------------------
# Tether solver properties
# --------------------------------------------------------------------------
@settings(max_examples=60, deadline=None)
@given(
    total_length=st.floats(min_value=10.0, max_value=120.0, allow_nan=False, allow_infinity=False),
    n_links=st.integers(min_value=1, max_value=100),
    mode=st.sampled_from(["uniform", "graded"]),
)
def test_compute_tether_segments_invariants(
    total_length: float,
    n_links: int,
    mode: str,
) -> None:
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        segs = compute_tether_segments(total_length, n_links, mode)

    assert TETHER_LINKS_MIN <= len(segs) <= TETHER_LINKS_MAX
    expected_n = max(TETHER_LINKS_MIN, min(TETHER_LINKS_MAX, n_links))
    assert len(segs) == expected_n
    assert all(math.isfinite(s) and s > 0.0 for s in segs)
    assert math.isclose(sum(segs), total_length, rel_tol=1e-6)

    if mode == "uniform":
        assert all(math.isclose(s, segs[0], rel_tol=1e-9) for s in segs)
    else:
        for a, b in zip(segs, segs[1:]):
            assert a + 1e-12 >= b


# --------------------------------------------------------------------------
# Video effects properties
# --------------------------------------------------------------------------
_DEPTH_VAL = st.one_of(
    st.just(0.0),
    st.just(-1.5),
    st.just(float("nan")),
    st.just(float("inf")),
    st.just(float("-inf")),
    st.floats(min_value=0.01, max_value=100.0, allow_nan=False, allow_infinity=False),
)


@settings(max_examples=60, deadline=None)
@given(
    h=st.integers(min_value=4, max_value=32),
    w=st.integers(min_value=4, max_value=32),
    dh=st.integers(min_value=4, max_value=32),
    dw=st.integers(min_value=4, max_value=32),
    fill_rgb=st.tuples(
        st.integers(min_value=0, max_value=255),
        st.integers(min_value=0, max_value=255),
        st.integers(min_value=0, max_value=255),
    ),
    depth_val=_DEPTH_VAL,
    preset=st.sampled_from(list(VISIBILITY_PRESETS.keys())),
)
def test_beer_lambert_fog_safe_and_valid(
    h: int,
    w: int,
    dh: int,
    dw: int,
    fill_rgb: tuple[int, int, int],
    depth_val: float,
    preset: str,
) -> None:
    rgb = np.full((h, w, 3), fill_rgb, dtype=np.uint8)
    depth = np.full((dh, dw), depth_val, dtype=np.float32)
    p = VISIBILITY_PRESETS[preset]
    out = apply_beer_lambert_fog(rgb, depth, p["beta_rgb"], p["bg_rgb"], p["far_clip"])
    assert out.shape == (h, w, 3)
    assert out.dtype == np.uint8


@settings(max_examples=60, deadline=None)
@given(
    depth_m=st.floats(min_value=0.05, max_value=25.0, allow_nan=False, allow_infinity=False),
    preset=st.sampled_from(list(VISIBILITY_PRESETS.keys())),
)
def test_beer_lambert_spectral_ordering(depth_m: float, preset: str) -> None:
    rgb = np.full((4, 4, 3), 255, dtype=np.uint8)
    depth = np.full((4, 4), depth_m, dtype=np.float32)
    p = VISIBILITY_PRESETS[preset]
    out = apply_beer_lambert_fog(rgb, depth, p["beta_rgb"], (0, 0, 0), 30.0)
    r_val, g_val, b_val = (int(out[0, 0, c]) for c in range(3))
    assert r_val <= g_val <= b_val


@settings(max_examples=60, deadline=None)
@given(
    silt=st.one_of(
        st.just(float("nan")),
        st.just(float("inf")),
        st.just(float("-inf")),
        st.floats(min_value=-5.0, max_value=5.0, allow_nan=False, allow_infinity=False),
    )
)
def test_sediment_brownout_valid_output(silt: float) -> None:
    rgb = np.full((12, 16, 3), (40, 120, 180), dtype=np.uint8)
    out = apply_sediment_brownout(rgb, silt)
    assert out.shape == rgb.shape
    assert out.dtype == np.uint8


@settings(max_examples=60, deadline=None)
@given(
    h=st.integers(min_value=8, max_value=120),
    w=st.integers(min_value=16, max_value=200),
    use_status=st.booleans(),
    state=st.sampled_from(["READY", "ACTIVE", "PASSED", "FAILED", "FREE", "UNKNOWN"]),
    score=st.one_of(
        st.none(),
        st.integers(min_value=-10, max_value=120),
        st.just(float("nan")),
        st.just("bad"),
    ),
    elapsed=st.one_of(
        st.none(),
        st.just(float("nan")),
        st.just(float("inf")),
        st.floats(min_value=-5.0, max_value=999.0, allow_nan=False, allow_infinity=False),
    ),
)
def test_draw_scoring_hud_never_crashes(
    h: int,
    w: int,
    use_status: bool,
    state: str,
    score: Any,
    elapsed: Any,
) -> None:
    rgb = np.full((h, w, 3), (20, 50, 70), dtype=np.uint8)
    status = (
        {
            "state": state,
            "score": score,
            "elapsed_s": elapsed,
            "warnings": ["SILT", "T\u2014WRAP\u00b0"],
        }
        if use_status
        else None
    )
    out = draw_scoring_hud(rgb, status, {"visibility": "murky", "depth_fog": True})
    assert out.shape == (h, w, 3)
    assert out.dtype == np.uint8
