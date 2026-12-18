"""Fastest maze shortest-path solver.

Hybrid strategy, chosen per maze:
  * Dense / small mazes: bidirectional BFS, expanding the smaller
    frontier one level at a time over a flat padded grid.
  * Sparse mazes: bucket A* (Manhattan heuristic).  A move toward E
    keeps f = g + h unchanged, a move away raises f by 2, so two
    stacks replace a heap.  A short probe BFS from E first catches
    a shut-in exit, and A* aborts to bidirectional BFS if the detour
    (f - Manhattan distance) grows large, where BFS is cheaper.

The grid keeps its newline column as a wall sentinel and gains a
wall row above and below, so neighbour indices are x-1, x+1, x-W,
x+W with no bounds or column checks.
"""
import os

# Translate grid bytes to 1 = wall/newline, 0 = open.
TABLE = bytes(1 if i in (35, 10) else 0 for i in range(256))


def bibfs(grid, W, s, e):
    """Bidirectional BFS; expand the smaller frontier, level by level.

    vis marks: 1 wall, 2 reached from S, 3 reached from E.  When a
    frontier cell touches the other side's region, that contact cell
    is on the other frontier (any deeper cell would already have
    claimed this side), so da + db + 1 is the exact shortest length.
    """
    vis = list(grid.translate(TABLE))
    vis[s] = 2
    vis[e] = 3
    fa = [s]
    fb = [e]
    da = db = 0
    while fa and fb:
        if len(fa) <= len(fb):
            nf = []
            ap = nf.append
            for x in fa:
                y = x - 1
                v = vis[y]
                if not v:
                    vis[y] = 2
                    ap(y)
                elif v == 3:
                    return da + db + 1
                y = x + 1
                v = vis[y]
                if not v:
                    vis[y] = 2
                    ap(y)
                elif v == 3:
                    return da + db + 1
                y = x - W
                v = vis[y]
                if not v:
                    vis[y] = 2
                    ap(y)
                elif v == 3:
                    return da + db + 1
                y = x + W
                v = vis[y]
                if not v:
                    vis[y] = 2
                    ap(y)
                elif v == 3:
                    return da + db + 1
            da += 1
            fa = nf
        else:
            nf = []
            ap = nf.append
            for x in fb:
                y = x - 1
                v = vis[y]
                if not v:
                    vis[y] = 3
                    ap(y)
                elif v == 2:
                    return da + db + 1
                y = x + 1
                v = vis[y]
                if not v:
                    vis[y] = 3
                    ap(y)
                elif v == 2:
                    return da + db + 1
                y = x - W
                v = vis[y]
                if not v:
                    vis[y] = 3
                    ap(y)
                elif v == 2:
                    return da + db + 1
                y = x + W
                v = vis[y]
                if not v:
                    vis[y] = 3
                    ap(y)
                elif v == 2:
                    return da + db + 1
            db += 1
            fb = nf
    return -1


def solve(chunk):
    c = chunk.find(b"\n")
    if c < 0:
        c = len(chunk)
    W = c + 1
    s = chunk.find(b"S") + W
    e = chunk.find(b"E") + W
    if e - s in (1, -1, W, -W):
        return 1
    grid = b"#" * W + chunk + b"\n" + b"#" * W
    cells = len(chunk)
    # Corridor / perfect / dense mazes: heuristic misleads, BFS wins.
    if cells < 2500 or chunk.count(b"#") * 100 >= 42 * cells:
        return bibfs(grid, W, s, e)

    vis = bytearray(grid.translate(TABLE))

    # Probe from E: if its region is small and shut in, A* from S
    # would scan the whole grid before concluding -1.
    pv = bytearray(vis)
    pv[e] = 2
    front = [e]
    d = 0
    seen = 1
    while front and seen <= 2500:
        nf = []
        ap = nf.append
        d += 1
        for x in front:
            y = x - 1
            if not pv[y]:
                if y == s:
                    return d
                pv[y] = 2
                ap(y)
            y = x + 1
            if not pv[y]:
                if y == s:
                    return d
                pv[y] = 2
                ap(y)
            y = x - W
            if not pv[y]:
                if y == s:
                    return d
                pv[y] = 2
                ap(y)
            y = x + W
            if not pv[y]:
                if y == s:
                    return d
                pv[y] = 2
                ap(y)
        seen += len(nf)
        front = nf
    if not front:
        return -1

    # Bucket A*: dirs[x] bitmask of moves that reduce Manhattan
    # distance to E (bit0 right, bit1 left, bit2 down, bit3 up).
    sr, sc = divmod(s, W)
    er, ec = divmod(e, W)
    rows = len(grid) // W

    def rowpat(down, up):
        base = (down << 2) | (up << 3)
        return bytes([base | 1]) * ec + bytes([base]) + bytes([base | 2]) * (W - ec - 1)

    dirs = rowpat(1, 0) * er + rowpat(0, 0) + rowpat(0, 1) * (rows - er - 1)
    cur = [s]
    nxt = []
    f = abs(sr - er) + abs(sc - ec)
    h0 = f
    cap = cells // 3
    exp = 0
    while cur:
        while cur:
            x = cur.pop()
            if vis[x] == 2:
                continue
            if x == e:
                return f
            vis[x] = 2
            exp += 1
            dd = dirs[x]
            y = x - W
            if not vis[y]:
                if dd & 8:
                    cur.append(y)
                else:
                    nxt.append(y)
            y = x - 1
            if not vis[y]:
                if dd & 2:
                    cur.append(y)
                else:
                    nxt.append(y)
            y = x + W
            if not vis[y]:
                if dd & 4:
                    cur.append(y)
                else:
                    nxt.append(y)
            y = x + 1
            if not vis[y]:
                if dd & 1:
                    cur.append(y)
                else:
                    nxt.append(y)
            if exp & 4095 == 0 and (exp > cap or (exp > 4096 and f > h0 + 48)):
                # Detour too large: bidirectional BFS is cheaper here.
                return bibfs(grid, W, s, e)
        cur, nxt = nxt, cur
        f += 2
    return -1


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = [n for n in os.listdir(in_dir) if n.endswith(".in")][0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [str(solve(chunk)) for chunk in data.split(b"\n\n")]
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, name[:-3] + ".out")
    fd = os.open(out_path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o644)
    with os.fdopen(fd, "wb") as fh:
        fh.write(("\n".join(answers) + "\n").encode())
    os.chmod(out_path, 0o644)


main()
