import os

# Two Buckets, Two Frontiers
# Hybrid shortest-path solver: the cheapest search depends on the maze.
# Small mazes go to a bidirectional bitset BFS (whole frontiers move in
# a handful of bigint shifts), dense mazes to a bidirectional byte BFS
# (or plain level BFS for narrow serpentines, where one frontier is
# already thin), and open mazes to an A* whose f-values only ever stay
# put or jump by two, so two buckets replace the heap. A pop budget
# abandons A* when the maze turns out not to suit it.

OPEN_BITS = bytes(48 if i in (35, 10) else 49 for i in range(256))
WALL_BYTES = bytes(1 if i in (35, 10) else 0 for i in range(256))


def bitset_bidir(m, w, s, e):
    """Bidirectional BFS with frontiers as Python-int bitsets.

    Bit i of every integer is cell i of the raw maze bytes (width w
    includes the newline, which is a wall, so shifts never wrap).
    """
    open_cells = int(m.translate(OPEN_BITS)[::-1], 2)
    front_s = 1 << s
    front_e = 1 << e
    seen_s = front_s
    seen_e = front_e
    dist_s = 0
    dist_e = 0
    while True:
        front_s = ((front_s << 1) | (front_s >> 1)
                   | (front_s << w) | (front_s >> w)) & open_cells & ~seen_s
        dist_s += 1
        if front_s & seen_e:
            return dist_s + dist_e
        if not front_s:
            return -1
        seen_s |= front_s
        front_e = ((front_e << 1) | (front_e >> 1)
                   | (front_e << w) | (front_e >> w)) & open_cells & ~seen_e
        dist_e += 1
        if front_e & seen_s:
            return dist_s + dist_e
        if not front_e:
            return -1
        seen_e |= front_e


def padded(m, w):
    """Wall-byte grid with a wall row above and below the maze.

    Newlines inside the maze are wall bytes too, so no neighbour
    lookup ever needs a bounds check. Returns grid, s, e in padded
    coordinates (shifted down one row).
    """
    grid = bytearray((b'#' * w + m + b'\n' + b'#' * w).translate(WALL_BYTES))
    return grid, m.find(83) + w, m.find(69) + w


def level_bfs(grid, w, s, e):
    seen = bytearray(len(grid))
    seen[s] = 1
    front = [s]
    dist = 0
    while front:
        dist += 1
        nxt = []
        append = nxt.append
        for x in front:
            for nb in (x - 1, x + 1, x - w, x + w):
                if not grid[nb] and not seen[nb]:
                    if nb == e:
                        return dist
                    seen[nb] = 1
                    append(nb)
        front = nxt
    return -1


def byte_bidir(grid, w, s, e):
    seen_s = bytearray(len(grid))
    seen_e = bytearray(len(grid))
    seen_s[s] = 1
    seen_e[e] = 1
    front_s = [s]
    front_e = [e]
    dist_s = 0
    dist_e = 0
    while front_s and front_e:
        # Always grow the thinner frontier.
        if len(front_s) <= len(front_e):
            dist_s += 1
            nxt = []
            append = nxt.append
            for x in front_s:
                for nb in (x - 1, x + 1, x - w, x + w):
                    if not grid[nb] and not seen_s[nb]:
                        if seen_e[nb]:
                            return dist_s + dist_e
                        seen_s[nb] = 1
                        append(nb)
            front_s = nxt
        else:
            dist_e += 1
            nxt = []
            append = nxt.append
            for x in front_e:
                for nb in (x - 1, x + 1, x - w, x + w):
                    if not grid[nb] and not seen_e[nb]:
                        if seen_s[nb]:
                            return dist_s + dist_e
                        seen_e[nb] = 1
                        append(nb)
            front_e = nxt
    return -1


def bucket_astar(grid, w, s, e, sr, sc, er, ec, budget):
    """A* with a Manhattan heuristic and two Dial buckets.

    A step toward the exit keeps f = g + h unchanged; a step away
    raises it by exactly two. So every live entry sits in the current
    bucket (f = F) or the next one (f = F + 2), and no heap is
    needed. Returns None if the pop budget runs out, meaning this
    maze does not suit A* and the caller should fall back.
    """
    dist = {s: 0}
    get = dist.get
    cur = [(s, sr, sc, 0)]
    nxt = []
    f_cur = abs(sr - er) + abs(sc - ec)
    pops = 0
    while cur or nxt:
        if not cur:
            cur, nxt = nxt, cur
            f_cur += 2
        x, r, c, d = cur.pop()
        if d != get(x):
            continue
        pops += 1
        if pops > budget:
            return None
        nd = d + 1
        # Each neighbour: index, row, col, and whether the step
        # moves toward the exit (same bucket) or away (next bucket).
        for nb, nr, nc, toward in (
                (x - 1, r, c - 1, c > ec),
                (x + 1, r, c + 1, c < ec),
                (x - w, r - 1, c, r > er),
                (x + w, r + 1, c, r < er)):
            if grid[nb]:
                continue
            if nb == e:
                # Generated from an f = F cell one step away, so the
                # answer F is already the lower bound: optimal.
                return nd
            if nd < get(nb, 1 << 30):
                dist[nb] = nd
                if toward:
                    cur.append((nb, nr, nc, nd))
                else:
                    nxt.append((nb, nr, nc, nd))
    return -1


def solve(m):
    w = m.find(10) + 1
    if w == 0:
        # Single-row maze: append the newline wall column ourselves.
        m = m + b'\n'
        w = len(m)
    rows = (len(m) + 1) // w
    cols = w - 1
    s = m.find(83)
    e = m.find(69)
    sr, sc = divmod(s, w)
    er, ec = divmod(e, w)
    if abs(sr - er) + abs(sc - ec) == 1:
        return 1
    cells = rows * cols
    if cells <= 2500:
        return bitset_bidir(m, w, s, e)
    density = m.count(35) / cells
    grid, ps, pe = padded(m, w)
    if density > 0.42:
        lo = rows if rows < cols else cols
        hi = cols if rows < cols else rows
        if lo <= 130 and hi >= 3 * lo:
            return level_bfs(grid, w, ps, pe)
        return byte_bidir(grid, w, ps, pe)
    if density <= 0.27:
        ans = bucket_astar(grid, w, ps, pe, sr, sc, er, ec, 24000)
        if ans is None:
            return level_bfs(grid, w, ps, pe)
        return ans
    ans = bucket_astar(grid, w, ps, pe, sr, sc, er, ec, 32000)
    if ans is None:
        return byte_bidir(grid, w, ps, pe)
    return ans


def main():
    in_dir = os.environ.get('MAKEFUN_INPUT_DIR', '/input')
    out_dir = os.environ.get('MAKEFUN_OUTPUT_DIR', '/output')
    name = [n for n in os.listdir(in_dir) if n.endswith('.in')][0]
    with open(os.path.join(in_dir, name), 'rb') as fh:
        data = fh.read()
    answers = []
    for chunk in data.split(b'\n\n'):
        chunk = chunk.strip(b'\n')
        if chunk:
            answers.append(str(solve(chunk)))
    out_name = name[:-3] + '.out'
    with open(os.path.join(out_dir, out_name), 'w') as fh:
        fh.write('\n'.join(answers) + '\n')


if __name__ == '__main__':
    main()
