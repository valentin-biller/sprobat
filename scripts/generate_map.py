#!/usr/bin/env python3
"""Regenerate maps/greenhouse.yaml + .pgm directly from the wall coordinates
in worlds/greenhouse.world.

This is a convenience generator for this specific hand-built world (exact
box geometry, no sensor noise) -- it lets `greenhouse_bringup.launch.py` be
turnkey without a SLAM pass. If you edit the world's geometry, either update
the constants below to match or, for a higher-fidelity map (recommended once
the world stops being simple boxes), run slam_toolbox instead -- see the
README "About the map" section.

    python3 scripts/generate_map.py
"""
import pathlib

RESOLUTION = 0.05  # metres/pixel
ORIGIN_X, ORIGIN_Y = -1.5, -0.5     # must match maps/greenhouse.yaml's `origin`
WORLD_W, WORLD_H = 9.0, 4.0          # matches boundary wall extents below

FREE, OCCUPIED = 254, 0
WALL_THICKNESS_PX = 2

OUT_DIR = pathlib.Path(__file__).resolve().parent.parent / 'src' / 'sprobat_greenhouse' / 'maps'


def build_grid():
    w = round(WORLD_W / RESOLUTION)
    h = round(WORLD_H / RESOLUTION)
    grid = [[FREE] * w for _ in range(h)]

    def world_to_px(x, y):
        col = round((x - ORIGIN_X) / RESOLUTION)
        row = h - 1 - round((y - ORIGIN_Y) / RESOLUTION)  # pgm row 0 = top = max y
        return row, col

    def draw_hline(x0, x1, y):
        r, c0 = world_to_px(x0, y)
        _, c1 = world_to_px(x1, y)
        c0, c1 = sorted((c0, c1))
        for dr in range(-WALL_THICKNESS_PX // 2, WALL_THICKNESS_PX // 2 + 1):
            rr = r + dr
            if 0 <= rr < h:
                for cc in range(max(0, c0), min(w, c1 + 1)):
                    grid[rr][cc] = OCCUPIED

    def draw_vline(x, y0, y1):
        r0, c = world_to_px(x, y0)
        r1, _ = world_to_px(x, y1)
        r0, r1 = sorted((r0, r1))
        for dc in range(-WALL_THICKNESS_PX // 2, WALL_THICKNESS_PX // 2 + 1):
            cc = c + dc
            if 0 <= cc < w:
                for rr in range(max(0, r0), min(h, r1 + 1)):
                    grid[rr][cc] = OCCUPIED

    # Must mirror worlds/greenhouse.world's boundary_* and crop_row_wall_* poses.
    draw_hline(-1.5, 7.5, -0.5)
    draw_hline(-1.5, 7.5, 3.5)
    draw_vline(-1.5, -0.5, 3.5)
    draw_vline(7.5, -0.5, 3.5)
    for y in (0.0, 1.0, 2.0, 3.0):
        draw_hline(0.0, 6.0, y)

    return grid, w, h


def main():
    grid, w, h = build_grid()
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    pgm_path = OUT_DIR / 'greenhouse.pgm'
    with open(pgm_path, 'w') as f:
        f.write(f'P2\n{w} {h}\n255\n')
        for row in grid:
            f.write(' '.join(str(v) for v in row) + '\n')

    yaml_path = OUT_DIR / 'greenhouse.yaml'
    yaml_path.write_text(
        'image: greenhouse.pgm\n'
        'mode: trinary\n'
        f'resolution: {RESOLUTION}\n'
        f'origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n'
    )
    print(f'Wrote {pgm_path} ({w}x{h}) and {yaml_path}')


if __name__ == '__main__':
    main()
