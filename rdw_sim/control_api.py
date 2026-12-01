"""Controller observations in metres, seconds and counterclockwise radians.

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
