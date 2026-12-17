"""Fastest maze shortest-path solver.

Bidirectional BFS over a whole-grid bitmask (Python big ints do the
frontier expansion in C), with a plain queue BFS fallback for
corridor-like mazes where the frontier stays tiny for many levels
(there the bitmask shifts would dominate).

Input: the single file in /input/<id>.in holding one or more mazes
separated by exactly one empty line.  Output: /output/<id>.out, one
answer line per maze.  When /input is absent (local runs) it reads
stdin and writes stdout instead.
"""

import os
import sys

_TABLE = bytes.maketrans(b"#.SE", b"0111")


def _queue_bfs(rows, height, width):
    """Plain BFS on a wall-padded grid; returns shortest moves or -1."""
    stride = width + 2
    grid = bytearray(b"#" * ((height + 2) * stride))
    start = target = -1
    for r, row in enumerate(rows):
        base = (r + 1) * stride + 1
        grid[base:base + width] = row
        s = row.find(83)  # 'S'
        if s >= 0:
            start = base + s
        e = row.find(69)  # 'E'
        if e >= 0:
            target = base + e
    dist = [-1] * len(grid)
    dist[start] = 0
    queue = [start]
    head = 0
    while head < len(queue):
        i = queue[head]
        head += 1
        d = dist[i] + 1
        for n in (i - 1, i + 1, i - stride, i + stride):
            if dist[n] < 0 and grid[n] != 35:  # not '#'
                if n == target:
                    return d
                dist[n] = d
                queue.append(n)
    return -1


def solve(rows):
    """Shortest S->E moves for one maze given as a list of bytes rows."""
    height = len(rows)
    width = len(rows[0])
    stride = width + 1  # one always-closed pad bit per row stops wrap
    open_mask = 0
    start = target = 0
    for r, row in enumerate(rows):
        open_mask |= int(row.translate(_TABLE), 2) << (r * stride + 1)
        s = row.find(83)
        if s >= 0:
            start = 1 << (r * stride + 1 + (width - 1 - s))
        e = row.find(69)
        if e >= 0:
            target = 1 << (r * stride + 1 + (width - 1 - e))

    visited_a = start
    visited_b = target
    frontier_a = start
    frontier_b = target
    rest_a = open_mask ^ start
    rest_b = open_mask ^ target
    level_a = level_b = 0

    while frontier_a and frontier_b:
        f = frontier_a
        nxt = ((f << 1) | (f >> 1) | (f << stride) | (f >> stride)) & rest_a
        rest_a ^= nxt
        frontier_a = nxt
        level_a += 1
        inter = frontier_a & visited_b
        if inter:
            # First meeting: the other side's distance is level_b or
            # level_b - 1 (anything smaller would have met earlier).
            if inter & (visited_b ^ frontier_b):
                return level_a + level_b - 1
            return level_a + level_b
        visited_a |= frontier_a

        f = frontier_b
        nxt = ((f << 1) | (f >> 1) | (f << stride) | (f >> stride)) & rest_b
        rest_b ^= nxt
        frontier_b = nxt
        level_b += 1
        inter = frontier_b & visited_a
        if inter:
            if inter & (visited_a ^ frontier_a):
                return level_a + level_b - 1
            return level_a + level_b
        visited_b |= frontier_b

        if level_a >= 160 and frontier_a.bit_count() + frontier_b.bit_count() <= 24:
            # Corridor maze: bitmask shifts cost more than walking cells.
            return _queue_bfs(rows, height, width)
    return -1


def main():
    in_dir = "/input"
    if os.path.isdir(in_dir):
        names = [n for n in os.listdir(in_dir) if n.endswith(".in")]
        if names:
            name = names[0]
            with open(os.path.join(in_dir, name), "rb") as fh:
                data = fh.read()
            answers = [str(solve(maze.split(b"\n")))
                       for maze in data.strip(b"\n").split(b"\n\n")]
            os.makedirs("/output", exist_ok=True)
            out_name = name[:-3] + ".out"
            with open(os.path.join("/output", out_name), "w") as fh:
                fh.write("\n".join(answers) + "\n")
            return
    data = sys.stdin.buffer.read()
    if data.strip():
        answers = [str(solve(maze.split(b"\n")))
                   for maze in data.strip(b"\n").split(b"\n\n")]
        sys.stdout.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
