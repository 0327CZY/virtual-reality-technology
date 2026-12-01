"""APF-S2T, independently implemented from Chen et al. (2024).

Jun-Jie Chen, Huan-Chang Hung, Yu-Ru Sun, Jung-Hong Chuang,
APF-S2T: Steering to Target Redirection Walking Based on Artificial Potential
Fields. IEEE TVCG 30(5), 2464--2473. DOI:10.1109/TVCG.2024.3372052.
Author manuscript:
https://cggm.cs.nycu.edu.tw/images/Researches/2024_APF-S2T%20Steering%20to%20Target%20Redirection%20Walking%20Based%20on%20Artificial%20Potential%20Fields/IEEE_VR_2024_APF_S2T_TVCG.pdf

Section 3.1: uniform physical samples, first-hit ray APF (Eq.1), intersection
of aligned physical/virtual visibility cells, and APF/(1+distance) (Eq.2).
Sections 3.2--3.3: gains (Eqs.3--5) and surface-normal reset target search.
No source code is copied from another toolkit.

Explicit implementation choices / framework adaptations:
* Paper section 4.2's 0.1m sample spacing and 104 degree steering cell are the
  defaults. The paper does not give n in Eq.1; use 72 uniform rays (5 degrees),
  configurable by apf_ray_count. This is a numerical parameter, not a claim
  that the authors used 72. APF values are cached per instance/static scene.
* A candidate's swept straight disc segment must be free in BOTH spaces.
  A collision-free capsule is convex, hence every point in it is visible
  from the origin: this tests visibility-cell membership without constructing
  the Suri visibility polygons. Angular cell membership is tested separately.
  The two artificial field-of-view edges are not clearance obstacles: the
  origin lies on them, so a literal positive clearance from all cell edges
  (section 3.1's wording) would make every candidate impossible. Real walls,
  obstacle edges, and occlusion are checked over the complete segment.
* The supplied radius is the clearance l, in both spaces. Touching is rejected
  by the common geometry routine. Other users are extra physical swept-disc
  exclusions only; the paper evaluated single users, not this extension.
* Gains use virtual/physical ratios and physical CCW rad/m. The simulator
  fixes virtual speed: solve Eqs.3/5 using physical distance=virtual_distance/gt.
  Eq.5's displayed inequality is followed; nearby prose says 'If not' although
  the equation assigns 1.26 when the angle EXCEEDS the curvature budget.
* Reset uses the nearest surface's free-side normal (the callback supplies a
  reason, not a contact surface). Physical cell is 170 degrees; embedded
  virtual cell retains 104 degrees, as section 3.3 only enlarges the former.
  Return an absolute heading; the simulator owns reset triggering/duration.
* Empty candidate set: neutral gains / None reset; no undocumented fallback
  target is presented as part of the paper. No target locking or rate limiting.
"""
from __future__ import annotations

import math
import time
from collections.abc import Mapping

from .geometry import (EPS, clearance, closest_point, edges,
                       point_segment_distance, segment_collision, wrap_angle)


def _get(state, name, default=None):
    return state.get(name, default) if isinstance(state, Mapping) else getattr(state, name, default)


def _freeze(polygon):
    return tuple((float(x), float(y)) for x, y in polygon)


def _ray_edges(border, obstacles):
    return tuple((a[0], a[1], b[0] - a[0], b[1] - a[1])
                 for polygon in (border, *obstacles) for a, b in edges(polygon))


def _ray_distance(origin, direction, segments):
    """Nearest positive first hit, including endpoints; no facing-wall shortcut."""
    px, py = origin
    dx, dy = direction
    nearest = math.inf
    for ax, ay, sx, sy in segments:
        denominator = dx * sy - dy * sx
        if abs(denominator) <= 1e-12:
            continue
        qx, qy = ax - px, ay - py
        t = (qx * sy - qy * sx) / denominator
        u = (qx * dy - qy * dx) / denominator
        if t >= -EPS and -EPS <= u <= 1.0 + EPS:
            nearest = min(nearest, max(0.0, t))
    return nearest


def ray_potential(position, border, obstacles=(), ray_count=72):
    """Chen et al., section 3.1 Eq.1: SUM of reciprocal first-hit distances.

    Finite-distance floor at 1e-9m only handles points on a surface. Samples
    used by the controller are interior points with positive clearance.
    """
    if isinstance(ray_count, bool) or not isinstance(ray_count, int) or ray_count < 4:
        raise ValueError("apf_ray_count must be an integer >= 4")
    segments = _ray_edges(_freeze(border), tuple(_freeze(p) for p in obstacles))
    return math.fsum(1.0 / max(1e-9, _ray_distance(position,
                     (math.cos(math.tau * i / ray_count), math.sin(math.tau * i / ray_count)),
                     segments)) for i in range(ray_count))


class ApfS2TController:
    """Stateful only for static APF caching; the target is recomputed each call."""

    def __init__(self):
        self._cache_key = None
        self._samples = ()
        self._physical_segments = ()
        self._virtual_key = None
        self._virtual_segments = ()
        self.last_target = None
        self.last_candidates_tested = 0
        self.sample_count = 0
        self.cache_builds = 0
        self.precompute_seconds = 0.0

    @staticmethod
    def _config(state):
        options = _get(state, "options", {}) or {}
        config = {"apf_sample_spacing": .1, "apf_ray_count": 72,
                  "apf_max_samples": 250000, "curvature_radius": 7.5,
                  "translation_min": .86, "translation_max": 1.26,
                  "rotation_min": .67, "rotation_max": 1.24}
        config.update(options)
        for key in ("apf_sample_spacing", "curvature_radius", "translation_min",
                    "translation_max", "rotation_min", "rotation_max"):
            value = float(config[key])
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be finite and positive")
            config[key] = value
        for key, minimum in (("apf_ray_count", 4), ("apf_max_samples", 1)):
            value = config[key]
            if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
                raise ValueError(f"{key} must be an integer >= {minimum}")
        for gain in ("translation", "rotation"):
            if not config[gain + "_min"] <= 1 <= config[gain + "_max"]:
                raise ValueError(f"{gain} gain bounds must bracket 1")
        return config

    def _prepare(self, state, config):
        border = _freeze(_get(state, "physical_border", ()))
        obstacles = tuple(_freeze(p) for p in _get(state, "physical_obstacles", ()))
        vborder = _freeze(_get(state, "virtual_border", ()))
        vobstacles = tuple(_freeze(p) for p in _get(state, "virtual_obstacles", ()))
        if len(border) < 3 or len(vborder) < 3:
            raise ValueError("APF-S2T requires closed physical and virtual borders")
        radius = float(_get(state, "radius", 0.0))
        if not math.isfinite(radius) or radius < 0:
            raise ValueError("radius must be finite and nonnegative")
        key = (border, obstacles, radius, config["apf_sample_spacing"], config["apf_ray_count"])
        if key != self._cache_key:
            start = time.perf_counter()
            spacing, count = config["apf_sample_spacing"], config["apf_ray_count"]
            xmin, xmax = min(p[0] for p in border), max(p[0] for p in border)
            ymin, ymax = min(p[1] for p in border), max(p[1] for p in border)
            nx = math.floor((xmax - xmin) / spacing + EPS) + 1
            ny = math.floor((ymax - ymin) / spacing + EPS) + 1
            if nx * ny > config["apf_max_samples"]:
                raise ValueError("APF sample budget exceeded; explicitly change apf_sample_spacing or apf_max_samples")
            segments = _ray_edges(border, obstacles)
            directions = tuple((math.cos(math.tau * i / count), math.sin(math.tau * i / count))
                               for i in range(count))
            samples = []
            for ix in range(nx):
                for iy in range(ny):
                    point = xmin + ix * spacing, ymin + iy * spacing
                    if clearance(point, border, obstacles) <= radius + EPS:
                        continue
                    potential = math.fsum(1.0 / max(1e-9, _ray_distance(point, d, segments))
                                          for d in directions)
                    samples.append((point[0], point[1], potential))
            self._cache_key = key
            self._physical_segments = segments
            self._samples = tuple(samples)
            self.sample_count = len(samples)
            self.cache_builds += 1
            self.precompute_seconds = time.perf_counter() - start
        # Enforce a changed resource limit even when an old geometric cache exists.
        if self.sample_count > config["apf_max_samples"]:
            raise ValueError("APF sample budget exceeded")
        vkey = vborder, vobstacles
        if vkey != self._virtual_key:
            self._virtual_key = vkey
            self._virtual_segments = _ray_edges(vborder, vobstacles)
        return border, obstacles, vborder, vobstacles, radius

    def _target(self, state, config, scene, heading=None, physical_fov=104.0):
        border, obstacles, vborder, vobstacles, radius = scene
        p = tuple(_get(state, "physical_position"))
        v = tuple(_get(state, "virtual_position"))
        h = float(_get(state, "physical_heading")) if heading is None else heading
        vh = float(_get(state, "virtual_heading"))
        others = _get(state, "others", ())
        ch, sh = math.cos(h), math.sin(h)
        # The physical sector can be 170 degrees on reset; virtual stays 104.
        cosine = math.cos(math.radians(min(physical_fov, 104.0) / 2))
        delta = vh - h  # inverse rigid embedding, physical sample -> virtual point
        cd, sd = math.cos(delta), math.sin(delta)
        ranked = []
        for x, y, potential in self._samples:
            dx, dy = x - p[0], y - p[1]
            distance = math.hypot(dx, dy)
            if distance <= EPS or dx * ch + dy * sh < distance * cosine - EPS:
                continue
            ranked.append((potential / (1.0 + distance), x, y, dx, dy, distance))
        ranked.sort()  # deterministic coordinate tie-break, not extra score terms
        self.last_candidates_tested = 0
        for _, x, y, dx, dy, distance in ranked:
            self.last_candidates_tested += 1
            point = x, y
            direction = dx / distance, dy / distance
            # Exact first-hit rejection is much cheaper than swept geometry for
            # the many ranked samples hidden behind a wall. It only rejects
            # necessary failures; final capsule checks still determine safety.
            if _ray_distance(p, direction, self._physical_segments) <= distance + radius + EPS:
                continue
            vdirection = cd * direction[0] - sd * direction[1], sd * direction[0] + cd * direction[1]
            if _ray_distance(v, vdirection, self._virtual_segments) <= distance + radius + EPS:
                continue
            if segment_collision(p, point, radius, border, obstacles):
                continue
            if any(point_segment_distance((ox, oy), p, point) <= radius + r + EPS
                   for ox, oy, r in others):
                continue
            vpoint = v[0] + cd * dx - sd * dy, v[1] + sd * dx + cd * dy
            if segment_collision(v, vpoint, radius, vborder, vobstacles):
                continue
            self.last_target = point
            return point
        self.last_target = None
        return None

    def gains(self, state):
        config = self._config(state)
        scene = self._prepare(state, config)
        target = self._target(state, config, scene)
        if target is None:
            return 1.0, 1.0, 0.0
        p = _get(state, "physical_position")
        heading = float(_get(state, "physical_heading"))
        error = wrap_angle(math.atan2(target[1] - p[1], target[0] - p[0]) - heading)
        turn = float(_get(state, "virtual_turn", 0.0))
        distance = float(_get(state, "virtual_distance", 0.0))
        if turn:
            # Eq.4. Sign of physical and virtual rotation is the same (positive ratios).
            rotation = (config["rotation_min"] if error * turn > EPS else
                        config["rotation_max"] if error * turn < -EPS else 1.0)
            return 1.0, rotation, 0.0
        if distance <= EPS:
            return 1.0, 1.0, 0.0
        ep = _ray_distance(p, (math.cos(heading), math.sin(heading)), self._physical_segments)
        vh = float(_get(state, "virtual_heading"))
        ev = _ray_distance(_get(state, "virtual_position"), (math.cos(vh), math.sin(vh)),
                           self._virtual_segments)
        aligned_translation = min(config["translation_max"],
                                  max(config["translation_min"], ev / max(ep, EPS)))
        maximum = 1.0 / config["curvature_radius"]
        # Consistent physical-distance solution of Eqs.3 and 5 for fixed virtual speed.
        translation = (config["translation_max"] if abs(error) >
                       maximum * distance / aligned_translation + EPS else aligned_translation)
        physical_distance = distance / translation
        curvature = max(-maximum, min(maximum, error / physical_distance))
        return translation, 1.0, curvature

    def reset(self, state, reason=None):
        config = self._config(state)
        scene = self._prepare(state, config)
        border, obstacles, _, _, _ = scene
        p = tuple(_get(state, "physical_position"))
        surfaces = []
        for polygon in (border, *obstacles):
            for a, b in edges(polygon):
                q = closest_point(p, a, b)
                surfaces.append((math.dist(p, q), p[0] - q[0], p[1] - q[1]))
        for x, y, radius in _get(state, "others", ()):
            surfaces.append((math.dist(p, (x, y)) - radius, p[0] - x, p[1] - y))
        _, nx, ny = min(surfaces)
        if math.hypot(nx, ny) <= EPS:
            self.last_target = None
            return None
        normal_heading = math.atan2(ny, nx)
        target = self._target(state, config, scene, normal_heading, physical_fov=170.0)
        return None if target is None else math.atan2(target[1] - p[1], target[0] - p[0])
