"""Fastest maze shortest-path solver.

Strategy (adaptive hybrid):
  * A maze with no walls is answered by its Manhattan distance, and a
    one-row / one-column maze by a direct scan between S and E.
  * Small mazes go straight to a cell-by-cell bidirectional BFS.
  * Larger mazes start with a bit-parallel BFS: the whole grid is one
    Python integer (one bit per cell, the newline byte of each row is a
    wall bit, so left/right shifts cannot wrap between rows) and each
    BFS level is a handful of C-implemented big-integer shifts and
    masks.  This is very fast while the frontier is wide.
  * When the frontier stays narrow (long corridors, perfect mazes),
    big-integer levels stop paying off, so the search hands its exact
    state -- visited set, current frontier and its depth -- over to a
    cell-by-cell bidirectional BFS that expands the smaller frontier.
    No explored work is thrown away, and the narrow-frontier cases that
    make pure bit-parallel search time out are handled by the cell BFS.

Cell BFS grid encoding: 0 = wall, 1 = open and unvisited,
2 = visited from S, 3 = visited from E.  A wall border row above and
below (plus the newline cells at each row end) makes every neighbour
index safe, so the inner loop needs no bounds checks.

Bidirectional invariant: the two frontiers hold cells at exact depths
da and db, the two visited sets are disjoint, so any S-E path is
longer than da + db.  The first expansion that steps into the other
visited set therefore proves the answer is exactly da + db + 1,
whichever side was expanded.
"""

import os
import sys

sys.set_int_max_str_digits(0)

# Translation tables, built once at import.
_bit_table = bytearray(b"1" * 256)
_bit_table[35] = 48  # '#' -> '0'
_bit_table[10] = 48  # newline -> '0'
BIT_TABLE = bytes(_bit_table)

_cell_table = bytearray(256)
for _ch in b".SE":
    _cell_table[_ch] = 1
CELL_TABLE = bytes(_cell_table)

# Expand one packed byte to eight bytes holding its bits, LSB first.
EXPAND8 = tuple(
    bytes((value >> shift) & 1 for shift in range(8)) for value in range(256)
)
ONE_TO_TWO = bytes.maketrans(b"\x01", b"\x02")

# Tuning constants (measured on generated suites; see README).
SMALL_CELLS = 900        # below this, skip the bit-parallel phase
BIT_GRACE = 96           # bit levels before the frontier-width check
BIT_CHECK_EVERY = 16     # levels between frontier-width checks
FRONTIER_DIVISOR = 5600  # switch when frontier < cells / this
BIT_DEPTH_CAP = 3000     # switch at this depth whatever the frontier


def cell_bfs(grid, stride, front_a, front_b, depth_a, depth_b):
    """Bidirectional BFS on an encoded bytearray grid.

    front_a / front_b are lists of cell indices at depths depth_a /
    depth_b; the grid already marks both visited sets.  Returns the
    shortest S-E distance, or -1 when a frontier dies out.
    """
    g = grid
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            nxt = []
            append = nxt.append
            for p in front_a:
                q = p - 1
                v = g[q]
                if v == 1:
                    g[q] = 2
                    append(q)
                elif v == 3:
                    return depth_a + depth_b + 1
                q = p + 1
                v = g[q]
                if v == 1:
                    g[q] = 2
                    append(q)
                elif v == 3:
                    return depth_a + depth_b + 1
                q = p - stride
                v = g[q]
                if v == 1:
                    g[q] = 2
                    append(q)
                elif v == 3:
                    return depth_a + depth_b + 1
                q = p + stride
                v = g[q]
                if v == 1:
                    g[q] = 2
                    append(q)
                elif v == 3:
                    return depth_a + depth_b + 1
            front_a = nxt
            depth_a += 1
        else:
            nxt = []
            append = nxt.append
            for p in front_b:
                q = p - 1
                v = g[q]
                if v == 1:
                    g[q] = 3
                    append(q)
                elif v == 2:
                    return depth_a + depth_b + 1
                q = p + 1
                v = g[q]
                if v == 1:
                    g[q] = 3
                    append(q)
                elif v == 2:
                    return depth_a + depth_b + 1
                q = p - stride
                v = g[q]
                if v == 1:
                    g[q] = 3
                    append(q)
                elif v == 2:
                    return depth_a + depth_b + 1
                q = p + stride
                v = g[q]
                if v == 1:
                    g[q] = 3
                    append(q)
                elif v == 2:
                    return depth_a + depth_b + 1
            front_b = nxt
            depth_b += 1
    return -1


def solve_small(maze, stride, start, goal):
    """Cell BFS directly on the maze bytes."""
    grid = bytearray(stride)
    grid += maze.translate(CELL_TABLE)
    grid += bytearray(stride)
    grid[start + stride] = 2
    grid[goal + stride] = 3
    return cell_bfs(grid, stride, [start + stride], [goal + stride], 0, 0)


def hand_over(open_mask, avail, frontier, depth, size, stride, goal_bit_index):
    """Convert bit-parallel state to a cell grid and finish with BFS.

    Bit i of the masks is cell i of the reversed maze string, which is
    itself a valid maze (rows reversed and in reverse order) with the
    same stride, so the converted grid needs no reordering.
    """
    visited = open_mask ^ avail
    packed_len = (size + 7) // 8
    open_bytes = b"".join(
        map(EXPAND8.__getitem__, avail.to_bytes(packed_len, "little"))
    )
    visited_bytes = b"".join(
        map(EXPAND8.__getitem__, visited.to_bytes(packed_len, "little"))
    ).translate(ONE_TO_TWO)
    # Per byte the two values are disjoint (0/1 and 0/2), so adding the
    # two byte strings as big integers cannot carry between bytes.
    merged = (
        int.from_bytes(open_bytes, "little")
        + int.from_bytes(visited_bytes, "little")
    ).to_bytes(len(open_bytes), "little")
    grid = bytearray(stride)
    grid += merged[:size]
    grid += bytearray(stride)
    grid[goal_bit_index + stride] = 3
    front_a = []
    f = frontier
    while f:
        low = f & -f
        front_a.append(low.bit_length() - 1 + stride)
        f ^= low
    return cell_bfs(
        grid, stride, front_a, [goal_bit_index + stride], depth, 0
    )


def solve_bit(maze, stride, start, goal, cells):
    """Bit-parallel BFS, handing over to cell BFS if the frontier narrows."""
    size = len(maze)
    open_mask = int(maze.translate(BIT_TABLE), 2)
    start_bit = 1 << (size - 1 - start)
    goal_bit_index = size - 1 - goal
    goal_bit = 1 << goal_bit_index
    avail = open_mask ^ start_bit
    frontier = start_bit
    depth = 0
    narrow_below = cells // FRONTIER_DIVISOR
    while True:
        depth += 1
        frontier = (
            (frontier << 1)
            | (frontier >> 1)
            | (frontier << stride)
            | (frontier >> stride)
        ) & avail
        if frontier & goal_bit:
            return depth
        if not frontier:
            return -1
        avail ^= frontier
        if (
            depth >= BIT_GRACE
            and depth % BIT_CHECK_EVERY == 0
            and (depth >= BIT_DEPTH_CAP or frontier.bit_count() < narrow_below)
        ):
            return hand_over(
                open_mask, avail, frontier, depth, size, stride,
                goal_bit_index,
            )


def solve(maze):
    """Shortest S-E distance for one maze (bytes, rows joined by LF)."""
    start = maze.find(b"S")
    goal = maze.find(b"E")
    first_newline = maze.find(b"\n")
    if first_newline < 0:
        cols = len(maze)
        rows = 1
    else:
        cols = first_newline
        rows = (len(maze) + 1) // (cols + 1)
    stride = cols + 1
    start_row, start_col = divmod(start, stride)
    goal_row, goal_col = divmod(goal, stride)
    manhattan = abs(start_row - goal_row) + abs(start_col - goal_col)
    if manhattan == 1:
        return 1
    if rows == 1 or cols == 1:
        lo, hi = (start, goal) if start < goal else (goal, start)
        if maze.find(b"#", lo, hi) < 0:
            return manhattan
        return -1
    if maze.count(b"#") == 0:
        return manhattan
    cells = rows * cols
    if cells < SMALL_CELLS:
        return solve_small(maze, stride, start, goal)
    return solve_bit(maze, stride, start, goal, cells)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = None
    for entry in os.listdir(in_dir):
        if entry.endswith(".in"):
            name = entry
            break
    if name is None:
        return
    with open(os.path.join(in_dir, name), "rb") as handle:
        data = handle.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [solve(maze) for maze in data.split(b"\n\n")]
    out_name = name[:-3] + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as handle:
        handle.write("".join("%d\n" % answer for answer in answers).encode())


if __name__ == "__main__":
    main()
