import heapq
from math import sqrt, hypot

# 8 distinct neighbours: (d_row, d_col)
next_field = [(1, 0), (1, 1), (0, 1), (-1, 1),
              (-1, 0), (-1, -1), (0, -1), (1, -1)]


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


def astar(start, goal, grid, heur=heuristic):
    '''grid[row][col]: '1' = obstacle, anything else is free (S, G, '0').
    Returns the shortest path as a list of [row, col] cells.
    Straight moves cost 1, diagonal moves cost sqrt(2).
    Diagonal moves are not allowed to cut the corner of an obstacle.
    '''
    n, m = len(grid), len(grid[0])
    start, goal = tuple(start), tuple(goal)

    g_value = {start: 0.0}
    came_from = {}
    open_heap = [(heur(start, goal), start)]
    closed = set()

    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        if current == goal:
            return reconstruct_path(came_from, current)
        closed.add(current)

        for dr, dc in next_field:
            nxt = (current[0] + dr, current[1] + dc)
            if not (0 <= nxt[0] < n and 0 <= nxt[1] < m):
                continue
            if grid[nxt[0]][nxt[1]] == '1':
                continue
            # no squeezing diagonally between two touching obstacles
            if dr != 0 and dc != 0:
                if grid[current[0] + dr][current[1]] == '1' or \
                   grid[current[0]][current[1] + dc] == '1':
                    continue

            new_g = g_value[current] + hypot(dr, dc)
            if new_g < g_value.get(nxt, float('inf')):
                g_value[nxt] = new_g
                came_from[nxt] = current
                heapq.heappush(open_heap, (new_g + heur(nxt, goal), nxt))

    raise Exception("Goal not found!")


def find_start_goal(grid):
    start = goal = None
    for i, row in enumerate(grid):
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


def getPath(inputFile):
    '''Used by gui.py: read a map text file and return the cell path.'''
    with open(inputFile, "r") as f:
        grid = [line.strip() for line in f if line.strip()]
    if not grid:
        raise Exception("Map must not be empty.")
    m = len(grid[0])
    for i, row in enumerate(grid):
        if len(row) != m:
            raise Exception("Incorrect input file format: line " + str(i) + ".")
    start, goal = find_start_goal(grid)
    return astar(start, goal, grid, heuristic)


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


if __name__ == "__main__":
    print(getPath(input()))
