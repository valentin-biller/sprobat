import pytest

from sprobat_greenhouse.waypoint_loader import (
    EAST,
    WEST,
    Row,
    load_field,
    other_side,
)

VALID_YAML = """
field:
  rows_y: [0.5, 1.5, 2.5]
  row_west_x: -0.5
  row_east_x: 6.5
  turnaround_west_x: -0.7
  turnaround_east_x: 6.7
  start_side: west
"""


@pytest.fixture
def yaml_file(tmp_path):
    def _write(content):
        p = tmp_path / 'waypoints.yaml'
        p.write_text(content)
        return str(p)
    return _write


def test_load_field_parses_geometry(yaml_file):
    field = load_field(yaml_file(VALID_YAML))

    assert [r.id for r in field.rows] == [1, 2, 3]
    assert [r.y for r in field.rows] == [0.5, 1.5, 2.5]
    assert field.west_x == pytest.approx(-0.5)
    assert field.east_x == pytest.approx(6.5)
    assert field.start_side == WEST


def test_endpoint_and_turnaround_by_side(yaml_file):
    field = load_field(yaml_file(VALID_YAML))

    assert field.endpoint_x(WEST) == pytest.approx(-0.5)
    assert field.endpoint_x(EAST) == pytest.approx(6.5)
    assert field.turnaround_x(WEST) == pytest.approx(-0.7)
    assert field.turnaround_x(EAST) == pytest.approx(6.7)


def test_other_side():
    assert other_side(WEST) == EAST
    assert other_side(EAST) == WEST


def test_rows_are_numbered_from_one(yaml_file):
    field = load_field(yaml_file(VALID_YAML))
    assert field.rows[0] == Row(id=1, y=0.5)


def test_load_field_rejects_missing_field(yaml_file):
    with pytest.raises(ValueError):
        load_field(yaml_file('not_field: []'))


def test_load_field_rejects_empty_rows(yaml_file):
    with pytest.raises(ValueError):
        load_field(yaml_file('field:\n  rows_y: []\n  row_west_x: 0.0\n'))


def test_load_field_rejects_bad_start_side(yaml_file):
    bad = VALID_YAML.replace('start_side: west', 'start_side: north')
    with pytest.raises(ValueError):
        load_field(yaml_file(bad))


def test_load_field_rejects_missing_key(yaml_file):
    # drop row_east_x
    partial = """
field:
  rows_y: [0.5]
  row_west_x: -0.5
  turnaround_west_x: -0.7
  turnaround_east_x: 6.7
"""
    with pytest.raises(ValueError):
        load_field(yaml_file(partial))


def test_load_field_missing_file_raises():
    with pytest.raises(FileNotFoundError):
        load_field('/nonexistent/path/waypoints.yaml')
