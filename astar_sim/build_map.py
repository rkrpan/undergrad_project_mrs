import sys
import yaml

RES = 0.05      # metres per grid cell (square cells)
MARGIN = 0.5    # empty border around the outermost object, metres
INFLATE = 0.15  # extra safety distance added to every obstacle radius, metres


# ----------------------------------------------------------------- world bounds
def getSize(config, margin=MARGIN):
    """Return (xmin, ymin, xmax, ymax) of everything in the world, plus a margin."""
    xs, ys = [], []

    for obs in config["obstacles"]:
        x, y, r = obs["x"], obs["y"], obs["radius"]
        xs.extend([x + r, x - r])
        ys.extend([y + r, y - r])

    for robot in config.get("crazyflies", []):
        xs.append(robot["pose"]["x"])
        ys.append(robot["pose"]["y"])

    for robot in config.get("ground_robots", []):
        xs.append(robot["pose"]["x"])
        ys.append(robot["pose"]["y"])

    tether = config.get("tether", {})
    for point in ("winch", "object", "goal"):
        if point in tether:
            xs.append(tether[point]["x"])
            ys.append(tether[point]["y"])

    return (min(xs) - margin, min(ys) - margin,
            max(xs) + margin, max(ys) + margin)


# ------------------------------------------------------------ coordinate changes
def world_to_cell(x, y, corner, res, rows, cols):
    """World (x, y) in metres -> grid (row, col). row follows y, col follows x."""
    col = int((x - corner[0]) / res)
    row = int((y - corner[1]) / res)
    row = min(max(row, 0), rows - 1)
    col = min(max(col, 0), cols - 1)
    return row, col


def cell_to_world(cell, corner, res):
    """Grid (row, col) -> world (x, y) of the cell centre, in metres."""
    return (corner[0] + (cell[1] + 0.5) * res,
            corner[1] + (cell[0] + 0.5) * res)


# --------------------------------------------------------------- the rasterizer
def fill_obstacles(grid, obstacles, corner, res, inflate=INFLATE):
    """Mark every cell covered by an obstacle as '1' (boundary AND interior).

    A cell is blocked when its centre lies inside the circle, i.e.
        (cx - ox)^2 + (cy - oy)^2 <= (radius + inflate)^2
    The circle is therefore a filled disc, not just an outline.
    `inflate` grows the disc so the planned path keeps a safety distance.
    Only the cells in the circle's bounding box are tested, so it stays fast.
    """
    rows, cols = len(grid), len(grid[0])

    for obs in obstacles:
        ox, oy = obs["x"], obs["y"]
        r = obs["radius"] + inflate

        # bounding box of the circle, in cells (clipped to the grid)
        col_min = max(int((ox - r - corner[0]) / res), 0)
        col_max = min(int((ox + r - corner[0]) / res) + 1, cols - 1)
        row_min = max(int((oy - r - corner[1]) / res), 0)
        row_max = min(int((oy + r - corner[1]) / res) + 1, rows - 1)

        for row in range(row_min, row_max + 1):
            cy = corner[1] + (row + 0.5) * res
            for col in range(col_min, col_max + 1):
                cx = corner[0] + (col + 0.5) * res
                if (cx - ox) ** 2 + (cy - oy) ** 2 <= r * r:
                    grid[row][col] = '1'


# ------------------------------------------------------------------ main builder
def buildMap(goal=None, start=None, yamlFileName="../scenarios/my_world.yaml",
             res=RES, inflate=INFLATE, write_file=True):
    """Build the occupancy grid.

    start / goal are optional (row, col) cells; by default they come from the
    tether 'object' and 'goal' positions in the YAML.
    Returns (grid, corner, res) where corner = (xmin, ymin) of the cell (0, 0).
    """
    with open(yamlFileName, "r") as yaml_file:
        config = yaml.safe_load(yaml_file)

    xmin, ymin, xmax, ymax = getSize(config)
    corner = (xmin, ymin)
    cols = int((xmax - xmin) / res) + 1
    rows = int((ymax - ymin) / res) + 1
    grid = [['0'] * cols for _ in range(rows)]

    # obstacles first, so that S and G are drawn on top of them
    fill_obstacles(grid, config["obstacles"], corner, res, inflate)

    if start is None:
        p = config["tether"]["object"]
        start = world_to_cell(p["x"], p["y"], corner, res, rows, cols)
    if goal is None:
        p = config["tether"]["goal"]
        goal = world_to_cell(p["x"], p["y"], corner, res, rows, cols)

    grid[start[0]][start[1]] = 'S'
    grid[goal[0]][goal[1]] = 'G'

    print(f"Map {rows}x{cols} cells, res {res} m, corner {corner}, "
          f"start {start} -> goal {goal}")

    if write_file:
        with open('map_big.txt', "w") as map_file:
            for row in grid:
                map_file.write("".join(row) + '\n')

    return grid, corner, res


if __name__ == "__main__":
    path = sys.argv[1] if len(sys.argv) > 1 else "../scenarios/my_world.yaml"
    buildMap(yamlFileName=path)
