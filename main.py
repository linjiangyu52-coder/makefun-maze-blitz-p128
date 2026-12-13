"""64-Maze Blitz solver: hybrid bit-parallel / scalar bidirectional BFS.

Each maze is packed into one Python int, one bit per cell (plus a wall
bit between rows, so shifts never wrap), and a whole BFS layer expands
with a few big-int shifts.  Two frontiers grow from S and E, always
expanding the smaller one, which makes walled-off pockets cheap: the
pocket side runs dry first.

When the smaller frontier stays tiny for many layers the maze is a
corridor, where big-int layers waste time on mostly-empty words; then
the search drops to per-cell BFS, walking single-cell frontiers down
corridors step by step, until a frontier fans out again and it
converts back to bitsets.
"""

import os
import sys

# Open cells ('.', 'S', 'E') become '1', walls '0', so int(grid, 2)
# is exactly the open-cell bitmask.  Cell i sits at bit (n-1-i).
_TO_BITS = bytes.maketrans(b".SE#", b"1110")
# '0'/'1' bytes back to 0/1 values, and 0/1 values to '0'/'1' bytes.
_TO_VALS = bytes.maketrans(b"01", b"\x00\x01")
_TO_CHARS = bytes.maketrans(b"\x00\x01", b"01")


def _cells_of(frontier, n):
    """Cell indices of the set bits of a frontier mask."""
    cells = []
    while frontier:
        low = frontier & -frontier
        cells.append(n - low.bit_length())
        frontier ^= low
    return cells


def _walk(grid, stride, mine, other, cell, dist, other_dist):
    """Follow a single-cell frontier down its corridor.

    Returns (answer, cell, dist): answer is set when the walk meets
    the other side or runs into a dead end (the whole component is
    then explored, so the exit is unreachable); otherwise cell is the
    junction cell where the corridor branches, at distance dist.
    """
    wall = 35  # '#'
    while True:
        nxt = -1
        branches = 0
        for j in (cell - 1, cell + 1, cell - stride, cell + stride):
            if grid[j] != wall and not mine[j]:
                branches += 1
                nxt = j
                if branches > 1:
                    break
        if branches == 0:
            return -1, cell, dist
        if branches > 1:
            return None, cell, dist
        if other[nxt]:
            return dist + 1 + other_dist, cell, dist
        mine[nxt] = 1
        cell = nxt
        dist += 1


def _scalar_phase(grid, stride, n, seen_a, seen_b, front_a, front_b,
                  dist_a, dist_b):
    """Per-cell bidirectional BFS continuing from the bitset state.

    Returns (answer, state): answer is an int when the search finished
    here, else None and state carries the bitset search onwards.
    The grid and visited arrays are padded with a wall row top and
    bottom, so neighbour indices never need bounds checks.
    """
    pad = b"#" * stride
    grid = pad + grid + pad
    zeros = bytes(stride)
    visited_a = bytearray(zeros)
    visited_a += format(seen_a, "b").zfill(n).encode().translate(_TO_VALS)
    visited_a += zeros
    visited_b = bytearray(zeros)
    visited_b += format(seen_b, "b").zfill(n).encode().translate(_TO_VALS)
    visited_b += zeros
    cells_a = [i + stride for i in _cells_of(front_a, n)]
    cells_b = [i + stride for i in _cells_of(front_b, n)]
    wall = 35  # '#'

    while cells_a and cells_b:
        if min(len(cells_a), len(cells_b)) > 24:
            seen_a = int(bytes(visited_a[stride:-stride]).translate(_TO_CHARS), 2)
            seen_b = int(bytes(visited_b[stride:-stride]).translate(_TO_CHARS), 2)
            front_a = 0
            for i in cells_a:
                front_a |= 1 << (n + stride - 1 - i)
            front_b = 0
            for i in cells_b:
                front_b |= 1 << (n + stride - 1 - i)
            return None, (seen_a, seen_b, front_a, front_b, dist_a, dist_b)
        if len(cells_a) <= len(cells_b):
            mine, other, cells = visited_a, visited_b, cells_a
            other_dist = dist_b
            expand_a = True
        else:
            mine, other, cells = visited_b, visited_a, cells_b
            other_dist = dist_a
            expand_a = False
        if len(cells) == 1:
            dist = dist_a if expand_a else dist_b
            answer, cell, dist = _walk(
                grid, stride, mine, other, cells[0], dist, other_dist)
            if answer is not None:
                return answer, None
            cells = [cell]
            if expand_a:
                dist_a, cells_a = dist, cells
            else:
                dist_b, cells_b = dist, cells
            # Fall through to a layer expansion from the junction.
        if expand_a:
            dist_a += 1
            dist = dist_a + dist_b
        else:
            dist_b += 1
            dist = dist_a + dist_b
        nxt = []
        append = nxt.append
        for i in cells:
            for j in (i - 1, i + 1, i - stride, i + stride):
                if grid[j] != wall and not mine[j]:
                    if other[j]:
                        return dist, None
                    mine[j] = 1
                    append(j)
        if expand_a:
            cells_a = nxt
        else:
            cells_b = nxt
    return -1, None


def solve_maze(rows, cols, grid):
    """grid: rows joined by '#' separators. Fewest steps S->E or -1."""
    stride = cols + 1
    n = len(grid)
    open_mask = int(grid.translate(_TO_BITS), 2)
    start = 1 << (n - 1 - grid.find(b"S"))
    goal = 1 << (n - 1 - grid.find(b"E"))

    seen_a, seen_b = start, goal
    front_a, front_b = start, goal
    size_a = size_b = 1
    dist_a = dist_b = 0
    avail_a = open_mask ^ start
    avail_b = open_mask ^ goal
    narrow_streak = 0
    narrow_needed = 12

    while front_a and front_b:
        if size_a <= size_b:
            f = front_a
            nxt = ((f >> 1) | (f << 1) | (f >> stride) | (f << stride)) & avail_a
            dist_a += 1
            if nxt & seen_b:
                return dist_a + dist_b
            seen_a |= nxt
            avail_a ^= nxt
            front_a = nxt
            size_a = nxt.bit_count()
        else:
            f = front_b
            nxt = ((f >> 1) | (f << 1) | (f >> stride) | (f << stride)) & avail_b
            dist_b += 1
            if nxt & seen_a:
                return dist_a + dist_b
            seen_b |= nxt
            avail_b ^= nxt
            front_b = nxt
            size_b = nxt.bit_count()

        if n >= 1500 and min(size_a, size_b) <= 8:
            narrow_streak += 1
            if narrow_streak >= narrow_needed and front_a and front_b:
                answer, state = _scalar_phase(
                    grid, stride, n, seen_a, seen_b, front_a, front_b,
                    dist_a, dist_b)
                if answer is not None:
                    return answer
                seen_a, seen_b, front_a, front_b, dist_a, dist_b = state
                size_a = front_a.bit_count()
                size_b = front_b.bit_count()
                avail_a = open_mask & ~seen_a
                avail_b = open_mask & ~seen_b
                narrow_streak = 0
                narrow_needed = 48
        else:
            narrow_streak = 0
    return -1


def solve(data):
    lines = data.split(b"\n")
    total = int(lines[0])
    answers = []
    idx = 1
    for _ in range(total):
        head = lines[idx].split()
        rows, cols = int(head[0]), int(head[1])
        grid = b"#".join(lines[idx + 1 : idx + 1 + rows])
        answers.append(str(solve_maze(rows, cols, grid)))
        idx += 1 + rows
    return "\n".join(answers) + "\n"


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    names = []
    if os.path.isdir(in_dir):
        names = [name for name in os.listdir(in_dir) if name.endswith(".in")]
    if names:
        name = names[0]
        with open(os.path.join(in_dir, name), "rb") as fh:
            data = fh.read()
        os.makedirs(out_dir, exist_ok=True)
        out_path = os.path.join(out_dir, name[:-3] + ".out")
        with open(out_path, "w") as fh:
            fh.write(solve(data))
    else:
        sys.stdout.write(solve(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
