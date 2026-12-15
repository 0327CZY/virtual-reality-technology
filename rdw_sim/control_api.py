"""Controller observations in metres, seconds and counterclockwise radians.

An optional prepare_frame(active_states, parked_discs) receives the same
pre-motion snapshot for all active users and (x, y, radius) for finished users.
It runs once before individual gains calls. No future waypoints are exposed.
Controllers implement ``gains(state)`` and may implement
``reset(state, reason) -> absolute_physical_heading | None`` and
``on_reset(state)``. Gains retain the legacy virtual/physical ratio convention.
The requested virtual distance is clipped to the next waypoint, before gain
application, and is zero while turning. Observations describe the pre-frame
snapshot; reset notifications replace only the chosen physical heading.
"""

from dataclasses import dataclass


Point = tuple[float, float]
Polygon = tuple[Point, ...]


@dataclass(frozen=True)
class ControlState:
    physical_position: Point
    physical_heading: float
    physical_border: Polygon
    physical_obstacles: tuple[Polygon, ...]
    virtual_position: Point
    virtual_heading: float
    virtual_border: Polygon
    virtual_obstacles: tuple[Polygon, ...]
    virtual_turn: float
    virtual_distance: float
    others: tuple[tuple[float, float, float], ...]
    user_id: str | int
    radius: float
    dt: float
    options: dict
