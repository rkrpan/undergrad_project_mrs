"""Rope-aware planning for the tether mission (no ROS in here, so it can be tested alone).

The rope runs   winch W -> UGV G -> UAV U -> object O   (all positions are world x, y in metres).
Every one of the three segments must be a straight line that does not touch an obstacle
(obstacles are the inflated cells of the grid from build_map.py).

How a mission is planned:
  1. A* finds the object's path, it is "string pulled" into long straight legs and cut into
     hops of at most `hop` metres.
  2. For every hop target T (where the UAV will hover and the winch pulls the object to):
       choose_guide() picks the UGV position G so that
         - W-G, G-U and G-T are free lines of sight,
         - the UGV can drive straight from its current spot to G without the rope
           (W-UGV-UAV) ever touching an obstacle on the way,
         - the UAV can fly straight from U to T without the rope touching an obstacle.
       Among all valid G, the one giving the shortest rope (and little UGV driving) wins.
  3. If no valid G exists the planner raises PlanError instead of letting the rope cut through a wall.
"""
from math import floor, hypot

try:  # inside the ROS package
    from undergrad_project_mrs.astar import astar, resample
except ImportError:  # standalone / tests
    from .astar import astar, resample


class PlanError(Exception):
    pass


def dist(p, q):
    return hypot(p[0] - q[0], p[1] - q[1])


def rope_length(W, G, U, O, h=0.0):
    """Length of the rope W-G-U-O when the UAV hovers at height h (object on the floor)."""
    return dist(W, G) + hypot(dist(G, U), h) + hypot(dist(U, O), h)


class World:
    """Occupancy grid (from build_map.buildMap) with world-coordinate queries."""

    def __init__(self, grid, corner, res):
        self.g = grid
        self.c = corner
        self.res = res
        self.rows = len(grid)
        self.cols = len(grid[0])

    def cell(self, p):
        return (floor((p[1] - self.c[1]) / self.res),
                floor((p[0] - self.c[0]) / self.res))

    def center(self, cell):
        return (self.c[0] + (cell[1] + 0.5) * self.res,
                self.c[1] + (cell[0] + 0.5) * self.res)

    def free(self, p):
        r, c = self.cell(p)
        return 0 <= r < self.rows and 0 <= c < self.cols and self.g[r][c] != '1'

    def los(self, p, q):
        """True if the straight line p-q stays in free space."""
        n = max(int(dist(p, q) / (self.res * 0.5)), 1)
        for i in range(n + 1):
            t = i / n
            if not self.free((p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)):
                return False
        return True

    def sweep(self, a, b, others, step=0.1):
        """A point moves a -> b in a straight line. True if, at every sample, it sees all `others`."""
        n = max(int(dist(a, b) / step), 1)
        for i in range(n + 1):
            t = i / n
            s = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            if not self.free(s):
                return False
            for o in others:
                if not self.los(s, o):
                    return False
        return True


def rope_violations(world, W, G, U, O):
    """Names of the rope segments that touch an obstacle (empty list = rope is clear)."""
    return [name for name, a, b in (('winch-UGV', W, G), ('UGV-UAV', G, U), ('UAV-object', U, O))
            if not world.los(a, b)]


# ------------------------------------------------------------------ object path
def string_pull(world, pts):
    """Keep only the points needed so that every straight leg is free."""
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not world.los(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def plan_object_path(world, start, goal, hop):
    s, g = world.cell(start), world.cell(goal)
    for name, c in (('object start', s), ('goal', g)):
        if not (0 <= c[0] < world.rows and 0 <= c[1] < world.cols) or world.g[c[0]][c[1]] == '1':
            raise PlanError(f'{name} is inside an obstacle or outside the map')
    try:
        cells = astar(s, g, world.g)
    except Exception as e:
        raise PlanError(f'A* found no path for the object: {e}')
    pts = [start] + [world.center(c) for c in cells[1:-1]] + [goal]
    pts = string_pull(world, pts)
    return resample(pts, hop)


# ------------------------------------------------------------------ UGV placement
def choose_guide(world, W, G, U, O, T, extras=(1.5, 3.0, 6.0, 12.0)):
    """Best UGV position for the hop where the UAV goes U -> T and the object O is pulled to T.

    Searches UGV spots whose rope W-G-T is at most `extra` metres longer than the straight line
    W-T, widening `extra` only when nothing valid is found (a rope that has to wrap around a wall
    is much longer than the straight line). Returns an (x, y) or None.
    """
    for extra in extras:
        p = _choose_guide(world, W, G, U, O, T, extra)
        if p is not None:
            return p
    return None


def _choose_guide(world, W, G, U, O, T, extra, w_move=0.3, max_tests=6000):
    base = dist(W, T)
    xs = [W[0], T[0], G[0]]
    ys = [W[1], T[1], G[1]]
    r0, c0 = world.cell((min(xs) - extra, min(ys) - extra))
    r1, c1 = world.cell((max(xs) + extra, max(ys) + extra))
    r0, c0 = max(r0, 0), max(c0, 0)
    r1, c1 = min(r1, world.rows - 1), min(c1, world.cols - 1)

    cands = []
    for r in range(r0, r1 + 1):
        for c in range(c0, c1 + 1):
            if world.g[r][c] == '1':
                continue
            p = world.center((r, c))
            rope = dist(W, p) + dist(p, T)
            if rope - base > extra:
                continue
            cands.append((rope + w_move * dist(G, p), p))
    cands.sort(key=lambda t: t[0])

    for _, p in cands[:max_tests]:
        if not (world.los(W, p) and world.los(p, U) and world.los(p, T) and world.los(G, p)):
            continue
        if not world.sweep(G, p, (W, U)):        # UGV drives G -> p, rope W-UGV-UAV
            continue
        if not world.sweep(U, T, (p, O)):        # UAV flies U -> T, rope UGV-UAV-object
            continue
        return p
    return None


def plan_mission(world, W, G, U, O, goal, hop):
    """Return (object_path, steps); each step = {'T': hover/pull target, 'G': UGV position}."""
    path = plan_object_path(world, O, goal, hop)
    steps = []
    g, u, o = G, U, O
    for k, T in enumerate(path[1:], start=1):
        if not world.los(o, T):
            raise PlanError(f'hop {k}: the object cannot move in a straight line to {T}')
        gn = choose_guide(world, W, g, u, o, T)
        if gn is None:
            raise PlanError(f'hop {k}: no UGV position keeps the rope clear of obstacles '
                            f'(UAV target {T[0]:.2f}, {T[1]:.2f})')
        steps.append({'T': T, 'G': gn})
        g, u, o = gn, T, T
    return path, steps
