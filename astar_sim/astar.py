from math import sqrt, hypot

MIN_NODE_DISTANCE = 5
next_field = [[1, 0],
              [1, -1],
              [1, 1],
              [0, 1],
              [-1, 1],
              [-1, 0],
              [-1, -1],
              [0, -1]
]

def heuristic(n, goal):
    '''Returns air distance between cells n and goal (in cells).'''
    return sqrt((n[0] - goal[0]) ** 2 + (n[1] - goal[1]) ** 2)


def reconstruct_path(came_from, current):
    path = [list(current)]
    while current in came_from:
        current = came_from[current]
        path.append(list(current))
    path.reverse()
    return path


def remove_multiple_in_a_row(path) -> list[list]:
    '''Removes nodes from a path if three or more in a row are collinear.'''
    if len(path) < 3:
        return path

    new_path = [path[0]]
    for i in range(1, len(path) - 1):
        prev = path[i - 1]
        curr = path[i]
        next = path[i + 1]

        if (prev[0] - curr[0]) * (next[1] - curr[1]) != (prev[1] - curr[1]) * (next[0] - curr[0]):
            new_path.append(curr)

    new_path.append(path[-1])
    return new_path

def remove_close_nodes(path, dist) -> list[list]:
    '''Optimizes the path. If the distance between two nodes of a path is less than dist, one of them is removed.'''
    new_path = [path[0]]
    for i in range(1, len(path)):
        prev = new_path[-1]
        curr = path[i]
        if heuristic(curr, prev) >= dist:
            new_path.append(curr)

    # REKURZIVNA OPTIMIZACIJA -- ne radi bas najbolje
    # repeat = False
    # for i in range(1, len(new_path), 1):
    #     if heuristic(new_path[i], new_path[i-1]) < dist:
    #         repeat = True
    # if repeat:
    #     new_path = remove_close_nodes(new_path, dist)

    return new_path

def optimize_path(path, dist) -> list[list]:
    path = remove_multiple_in_a_row(path)
    path = remove_close_nodes(path, dist)
    return path

def find_start_goal(map):
    start = goal = None
    for i, row in enumerate(map):
        for j, c in enumerate(row):
            if c == 'S':
                start = [i, j]
            elif c == 'G':
                goal = [i, j]
    if start is None:
        raise Exception('Start not found!')
    if goal is None:
        raise Exception('Goal not found!')
    return start, goal

def astar(start, goal, map, heur):
    ''' s = start node, g = goal, map is n*m witn 1 = obstacle,
        S = start, G = goal and 0 = empty field. Heur is the
        heuristic function.
    '''
    n = len(map)
    m = len(map[0])

    start = tuple(start)
    goal = tuple(goal)

    node_set = {start}
    came_from = {}
    
    inf = n * m * 11
    g_value = [[ inf for j in range (m)] for i in range (n)]
    f_value = [[ inf for j in range (m)] for i in range (n)]

    g_value[start[0]][start[1]] = 0
    f_value[start[0]][start[1]] = heur(start, goal)

    while len(node_set) > 0:
        current = min(node_set, key=lambda x: \
            g_value[x[0]][x[1]] + heur(x, goal)
        )
        if current == goal:
            return reconstruct_path(came_from , current)
        
        node_set.discard(current)
        for inc in next_field:
            next = (current[0] + inc[0], current[1] + inc[1])
            
            if not (0 <= next[0] < n and 0 <= next[1] < m):
                continue
            if map[next[0]][next[1]] == '1':
                continue
            
            new_g_value = g_value[current[0]][current[1]] + 1

            if (new_g_value < g_value[next[0]][next[1]]):
                came_from[next] = current
                g_value[next[0]][next[1]] = new_g_value
                f_value[next[0]][next[1]] = new_g_value + heur(next, goal)

                if next not in node_set:
                    node_set.add(next)

    raise Exception("Goal not found!")


def find_start_goal(map):
    start = goal = None
    for i, row in enumerate(map):
        for j, c in enumerate(row):
            if c == 'S':
                start = [i, j]
            elif c == 'G':
                goal = [i, j]
    if start is None:
        raise Exception('Start not found!')
    if goal is None:
        raise Exception('Goal not found!')
    return start, goal


# ---------------------------------------------------------- path post-processing
def simplify(path):
    '''Keep only the cells where the direction changes.'''
    if len(path) < 3:
        return [tuple(p) for p in path]
    out = [tuple(path[0])]
    for a, b, c in zip(path, path[1:], path[2:]):
        if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1]):
            out.append(tuple(b))
    out.append(tuple(path[-1]))
    return out


def resample(points, hop):
    '''points: world (x, y) polyline. Insert extra points so that no two
    neighbours are further apart than `hop` metres. Corners are kept.'''
    out = [points[0]]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        d = hypot(x1 - x0, y1 - y0)
        k = max(int(d // hop) + (1 if d % hop > 1e-9 else 0), 1)
        for i in range(1, k + 1):
            out.append((x0 + (x1 - x0) * i / k, y0 + (y1 - y0) * i / k))
    return out

def getPath(inputFile):
    '''Returns the a* path. inputFile should be "map_big.txt"'''
    try:
        with open(inputFile, "r") as f:
            map = [line.strip() for line in f if line.strip()]
    except FileNotFoundError:
        print("FILE NOT FOUND")

    n = len(map)
    if n == 0:
        raise Exception("Map must not be empty.")
    m = len(map[0])
    for i, row in enumerate(map):
        if (len(row) != m):
            raise Exception("Incorrect input file format: line " + str(i) + ".")

    start, goal = find_start_goal(map)

    # astar
    path = astar(start, goal, map, heuristic)
    removed_multiples_path = remove_multiple_in_a_row(path)
    #print("Path witn removed multiple nodes in a row: ", removed_multiples_path)
    optimized_path = optimize_path(removed_multiples_path, MIN_NODE_DISTANCE)
    print("Optimized path: ", optimized_path)
    return optimized_path

if __name__ == "__main__":
    print(getPath(input()))
