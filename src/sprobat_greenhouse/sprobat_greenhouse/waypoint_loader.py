"""Load the greenhouse field geometry for boustrophedon coverage.

Rather than a fixed, pre-ordered list of waypoints, the field is described
*geometrically* -- row centrelines plus the headland x-limits -- and
mission_node builds the actual NavigateToPose goals at runtime. That keeps the
mission **direction-aware**: when a row is skipped (blocked), the next row is
entered from whichever headland the robot is currently in, instead of always
from a fixed end, which would otherwise force a wasteful cross-field detour.

Kept free of rclpy so it can be unit tested without a ROS runtime -- see
test/test_waypoint_loader.py.
"""
from dataclasses import dataclass
from typing import List

import yaml

WEST = 'west'
EAST = 'east'


def other_side(side: str) -> str:
    return EAST if side == WEST else WEST


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Row:
    id: int
    y: float


@dataclass(frozen=True)
class FieldPlan:
    """Geometry of the crop field, in the map frame.

    rows              -- crop rows in coverage order, each a centreline y.
    west_x / east_x   -- x of the coverage endpoints just inside each headland.
    turnaround_*_x    -- x of the turn pose in each headland (centre of the free
                         lane) used to convert the 180 deg row-to-row reversal
                         into two gentle arcs.
    start_side        -- headland the robot starts nearest ('west' or 'east').
    """
    rows: List[Row]
    west_x: float
    east_x: float
    turnaround_west_x: float
    turnaround_east_x: float
    start_side: str

    def endpoint_x(self, side: str) -> float:
        return self.west_x if side == WEST else self.east_x

    def turnaround_x(self, side: str) -> float:
        return self.turnaround_west_x if side == WEST else self.turnaround_east_x


def load_field(yaml_path: str) -> FieldPlan:
    with open(yaml_path, 'r') as f:
        data = yaml.safe_load(f)

    field = data.get('field') if data else None
    if not field:
        raise ValueError(f'{yaml_path} has no "field" section')

    rows_y = field.get('rows_y')
    if not rows_y:
        raise ValueError(f'{yaml_path} "field" has no "rows_y" entries')
    rows = [Row(id=i + 1, y=float(y)) for i, y in enumerate(rows_y)]

    start_side = field.get('start_side', WEST)
    if start_side not in (WEST, EAST):
        raise ValueError(f'start_side must be "west" or "east", got {start_side!r}')

    try:
        return FieldPlan(
            rows=rows,
            west_x=float(field['row_west_x']),
            east_x=float(field['row_east_x']),
            turnaround_west_x=float(field['turnaround_west_x']),
            turnaround_east_x=float(field['turnaround_east_x']),
            start_side=start_side,
        )
    except KeyError as exc:
        raise ValueError(f'{yaml_path} "field" missing key {exc}') from exc
