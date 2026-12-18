import yaml

MAP_HEIGHT = 500 # initial map height ~ n
MAP_WIDTH = 500 # initial map width ~ m
SQUAREOBSTACLES = True # obstacles are ? squares : circles
safety_perimiter = 0.2

# get max and min world coordinates and output map size and top left corner coordinates
def getSize(config) -> tuple[tuple[float, float], tuple[float, float]]:
    '''Calculates: min and max world coordinates. \n
    Returns: map size, top left corner coordinates.'''
    xs = []
    ys = []

    # obstacles
    for obs in config["obstacles"]:
        x, y, r = obs["x"], obs["y"], obs["radius"]
        xs.extend([x + r, x - r])
        ys.extend([y + r, y - r])

    # crazyflies
    for crazyfly in config["crazyflies"]:
        xs.append(crazyfly["pose"]["x"])
        ys.append(crazyfly["pose"]["y"])

    # ground_robots
    for ground_robot in config["ground_robots"]:
        xs.append(ground_robot["pose"]["x"])
        ys.append(ground_robot["pose"]["y"])

    # tether
    tether = config.get("tether", {})
    for point in ("winch", "object", "goal"):
        xs.append(tether[point]["x"])
        ys.append(tether[point]["y"])

    for corner in config["corners"]:
        xs.append(tether[point]["x"])
        ys.append(tether[point]["y"])
        

    # find global bounds and return map size
    xplus, xminus = max(xs), min(xs)
    yplus, yminus = max(ys), min(ys)    
    return (xplus - xminus, yplus - yminus), (xminus, yminus)
    return xplus, xminus, yplus, yminus

###################################################################################

def path_to_real(path, corner, map_size) -> list[tuple[int, int]]:
    real_world_path = []

    for point in path:
        real_world_path.append(list(cell_to_world(point, corner, map_size)))
    return real_world_path

def world_to_cell(x, y, corner: tuple, map_size: tuple, rows: int, cols: int) -> tuple[int, int]:
    """World (x, y) in metres -> map (row, col). row follows y, col follows x."""
    col = int((x - corner[0]) / map_size[0] * cols)
    row = int((y - corner[1]) / map_size[1] * rows)
    row = min(max(row, 0), rows - 1)
    col = min(max(col, 0), cols - 1)
    return row, col

def cell_to_world(cell: tuple, corner: tuple, map_size: tuple) -> tuple[float, float]:
    """map (row, col) -> world (x, y) of the cell centre, in metres."""
    return (corner[0] + (cell[1] + 0.5) * map_size[0] / MAP_WIDTH,
            corner[1] + (cell[0] + 0.5) * map_size[1] / MAP_HEIGHT)

def fill_obstacles(map, obstacles, corner, map_size, safety_perimiter):
    """Mark every cell covered by an obstacle as '1' (boundary AND interior).
 
    A cell is blocked when its centre lies inside the circle, i.e.
        (cx - ox)^2 + (cy - oy)^2 <= (radius + inflate)^2
    The circle is therefore a filled disc, not just an outline.
    `inflate` grows the disc so the planned path keeps a safety distance.
    Only the cells in the circle's bounding box are tested, so it stays fast.
    """
    rows, cols = len(map), len(map[0])
    coef = map_size[0] / cols
    for obs in obstacles:
        ox, oy = obs["x"], obs["y"]
        r = obs["radius"] + safety_perimiter
        unsafe_r = obs["radius"]
 
        # bounding box of the circle, in cells (clipped to the map)
        col_min = max(int((ox - r - corner[0]) / map_size[0] * cols), 0)
        col_max = min(int((ox + r - corner[0]) / map_size[0] * cols) + 1, cols - 1)
        row_min = max(int((oy - r - corner[1]) / map_size[1] * rows), 0)
        row_max = min(int((oy + r - corner[1]) / map_size[1] * rows) + 1, rows - 1)
        for row in range(row_min, row_max + 1):
            cy = corner[1] + (row + 0.5) * map_size[1] / rows 
            for col in range(col_min, col_max + 1):
                cx = corner[0] + (col + 0.5) * map_size[0] / cols
                if map[row][col] == '2' or ((cx - ox) ** 2 + (cy - oy) ** 2) - (unsafe_r ** 2) <= 0.01:
                    map[row][col] = '2'
                elif SQUAREOBSTACLES or (cx - ox) ** 2 + (cy - oy) ** 2 <= r * r:
                    map[row][col] = '1'

    

###################################################################################

# if a coordinate is out of bounds...
def fix(coord, bound):
    if coord >= bound:
        coord = bound-1
    if coord < 0:
        coord = 0
    return coord

# adjust world coordinates to map coordinates
def adjust(point: tuple[float, float], map_size: tuple[float, float], corner: tuple[float, float]) -> tuple[int, int]:
    global MAP_WIDTH, MAP_HEIGHT
    col = int ( (point[0] - corner[0]) / map_size[0] * MAP_WIDTH )
    row = int ( (point[1] - corner[1]) / map_size[1] * MAP_HEIGHT )
    col = fix(col, MAP_WIDTH)
    row = fix(row, MAP_HEIGHT)
    return (row, col)

def getMapConfig(yamlFileName: str):
    with open(yamlFileName, "r") as yaml_file:
        config = yaml.safe_load(yaml_file)
    config["corners"] = {
        "upper_right": {"x": 2.0, "y": 2.0},
        "lower_left": {"x": -2.0, "y": -2.0}
    }
    return config


# create the map_big.txt file with all necessary data
def buildMap(
        width: int=None, 
        height: int=None,
        goal: tuple[int, int]=None, 
        start: tuple[int, int]=None, 
        yamlFileName: str = "../scenarios/my_world.yaml") -> tuple[tuple[list[list[str]]], tuple[float, float], tuple[float, float]]:
    print("Building the map...")
    global MAP_HEIGHT, MAP_WIDTH
    if width is not None:
        MAP_WIDTH = width
    if height is not None:
        MAP_HEIGHT = height
 

    # obstacle import from .yaml
    config = getMapConfig(yamlFileName)

    # get world size and top left corner coordinates
    map_size, corner = getSize(config)

    #MAP_HEIGHT = max(1, round(MAP_WIDTH * (map_size[1] / map_size[0])))

    print("points: ", start, "->", goal, ", size: ", map_size, ", corner: ", corner)

    map = [['0'] * (MAP_WIDTH) for i in range(MAP_HEIGHT)]

    # put the obstacles into the map
    #todo
    fill_obstacles(map, config["obstacles"], corner, map_size, safety_perimiter=safety_perimiter)


    # put start an goal on the map
    if start is None:
        pos = config["tether"]["object"]
        start = (pos["x"], pos["y"])
        start = adjust(start,  map_size, corner)
    if goal is None:
        pos = config["tether"]["goal"]
        goal = (pos["x"], pos["y"])
        goal  = adjust(goal,   map_size, corner)
    print("start and goal:", start, goal, f'; map size: {len(map)} {len(map[0])}')
    map[start[0]][start[1]] = 'S'
    map[goal[0]][goal[1]] = 'G'

    # write the map to 'map_big.txt'
    with open('map_big.txt', "w") as map_file:
        for i in range(MAP_HEIGHT):
            map_file.write("".join(map[i]) + '\n')
    print("Map built succesfully!")

    return map, corner, map_size

if __name__ == "__main__":
    buildMap()