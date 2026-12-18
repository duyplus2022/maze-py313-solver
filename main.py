"""Fastest Python 3.13 Maze Shortest-Path Solver.

Strategy: exact bidirectional BFS in three gears.
  1. O(1)/O(R+C) monotone shortcuts (adjacent, straight or L-shaped
     Manhattan-optimal paths, boxed-in endpoints).
  2. Chessboard half-bitset bidirectional BFS: the grid is split by
     cell parity into two Python ints, so one expansion step is a
     handful of big-int shifts and ANDs over half the cells.
  3. A flat bytearray corridor solver with a straight-run sprint for
     narrow serpentine mazes, where bitset expansion would crawl.
Pure standard library; only `os` is imported.
"""

import os

# Map a grid byte to '1' when the cell is open ('.', 'S', 'E'), else '0',
# so int(bits, 2) turns a whole maze into a bitmask in one C call.
_OPEN_BITS = bytes(49 if i in (46, 83, 69) else 48 for i in range(256))

_WALL = 35
_OPEN = 46


def _step_side(g, width, front, own, foe):
    """Advance one BFS side by one level on the flat grid `g`.

    Returns (new_frontier, steps, status): status 1 means the foe's
    territory was touched (answer = total + steps), -1 means this
    side is exhausted (no path), 0 means keep going. A lone frontier
    cell sprints down a straight one-cell-wide corridor instead of
    paying one Python loop turn per cell.
    """
    if len(front) != 1:
        nxt = []
        add = nxt.append
        for u in front:
            v = u + 1
            c = g[v]
            if c == _OPEN:
                g[v] = own
                add(v)
            elif c == foe:
                return None, 1, 1
            v = u - 1
            c = g[v]
            if c == _OPEN:
                g[v] = own
                add(v)
            elif c == foe:
                return None, 1, 1
            v = u + width
            c = g[v]
            if c == _OPEN:
                g[v] = own
                add(v)
            elif c == foe:
                return None, 1, 1
            v = u - width
            c = g[v]
            if c == _OPEN:
                g[v] = own
                add(v)
            elif c == foe:
                return None, 1, 1
        if not nxt:
            return None, 0, -1
        return nxt, 1, 0

    u = front[0]
    steps = 0
    heading = 0
    while True:
        if heading:
            side = width if heading in (1, -1) else 1
            while g[u + side] <= _WALL and g[u - side] <= _WALL and g[u + heading] == _OPEN:
                u += heading
                g[u] = own
                steps += 1
        steps += 1
        a = u + 1
        ca = g[a]
        b = u - 1
        cb = g[b]
        c = u + width
        cc = g[c]
        d = u - width
        cd = g[d]
        if ca == foe or cb == foe or cc == foe or cd == foe:
            return None, steps, 1
        nxt = []
        if ca == _OPEN:
            g[a] = own
            nxt.append(a)
        if cb == _OPEN:
            g[b] = own
            nxt.append(b)
        if cc == _OPEN:
            g[c] = own
            nxt.append(c)
        if cd == _OPEN:
            g[d] = own
            nxt.append(d)
        if not nxt:
            return None, steps, -1
        if len(nxt) > 1:
            return nxt, steps, 0
        heading = nxt[0] - u
        u = nxt[0]


def _solve_corridor(chunk, width, s_idx, e_idx):
    """Bidirectional flat BFS; the fallback for narrow corridors."""
    pad = b"#" * width
    g = bytearray(pad + chunk + pad)
    s = s_idx + width
    e = e_idx + width
    g[s] = 65
    g[e] = 66
    fwd = [s]
    bwd = [e]
    dist = 0
    while fwd and bwd:
        if len(fwd) <= len(bwd):
            fwd, steps, status = _step_side(g, width, fwd, 65, 66)
        else:
            bwd, steps, status = _step_side(g, width, bwd, 66, 65)
        dist += steps
        if status:
            return dist if status == 1 else -1
    return -1


def _grow(x, mask, half, half1, parity):
    """One chessboard expansion step: parity cells reach the other colour."""
    if parity == 0:
        return (x | (x >> 1) | (x << half) | (x >> half1)) & mask
    return (x | (x << 1) | (x >> half) | (x << half1)) & mask


def _solve_bitset(chunk, width, rows, cols, s_idx, e_idx, sr, sc, er, ec, md):
    """Chessboard half-bitset bidirectional BFS over one maze.

    Cells are numbered row-major with an odd stride, then split by
    index parity: even cells live in one int, odd cells in another,
    each at index//2. Neighbours of an even cell are odd and sit at
    fixed offsets in the odd int, so expansion is pure big-int work.
    `dist` counts both sides' steps together; the two sides share a
    parity after alignment, so they can only meet at dist == answer.
    """
    if cols & 1:
        work = chunk.replace(b"\n", b"#\n")
        stride = cols + 2
        s_cell = sr * stride + sc
        e_cell = er * stride + ec
    else:
        work = chunk
        stride = width
        s_cell = s_idx
        e_cell = e_idx

    total = rows * stride
    half = stride >> 1
    half1 = half + 1
    bits = work.translate(_OPEN_BITS)

    # Orient so S and E sit near bit 0: smaller ints, cheaper shifts.
    if sr + er > rows:
        s_cell = total - 1 - s_cell
        e_cell = total - 1 - e_cell
        if total & 1:
            mask_even = int(bits[0::2], 2)
            mask_odd = int(bits[1::2], 2)
        else:
            mask_even = int(bits[1::2], 2)
            mask_odd = int(bits[0::2], 2)
    else:
        if total & 1:
            mask_even = int(bits[-1::-2], 2)
            mask_odd = int(bits[-2::-2], 2)
        else:
            mask_even = int(bits[-2::-2], 2)
            mask_odd = int(bits[-1::-2], 2)
    masks = (mask_even, mask_odd)

    parity = s_cell & 1
    fwd = 1 << (s_cell >> 1)
    bwd = 1 << (e_cell >> 1)
    dist = 0

    # Align parities: after this both sides expand in lockstep and
    # `dist` keeps the same parity as the Manhattan distance.
    if parity != (e_cell & 1):
        fwd = _grow(fwd, masks[1 - parity], half, half1, parity)
        parity = 1 - parity
        dist = 1

    narrow_limit = 16 if total >= 30000 else 4
    corridor_checks = [48, 192]

    def maybe_corridor(f0, b0):
        if not corridor_checks or dist < corridor_checks[0]:
            return False
        corridor_checks.pop(0)
        return ((fwd ^ f0).bit_count() <= narrow_limit
                and (bwd ^ b0).bit_count() <= narrow_limit)

    # The two expansion shapes, unrolled: from parity 0 the neighbours
    # sit at offsets -1, +half, -half1 in the odd int; from parity 1
    # at +1, -half, +half1 in the even int. Inlining them here keeps
    # the hot loops free of function-call overhead.
    def expand4(f, b, p):
        if p == 0:
            f = (f | (f >> 1) | (f << half) | (f >> half1)) & mask_odd
            b = (b | (b >> 1) | (b << half) | (b >> half1)) & mask_odd
            f = (f | (f << 1) | (f >> half) | (f << half1)) & mask_even
            b = (b | (b << 1) | (b >> half) | (b << half1)) & mask_even
            f = (f | (f >> 1) | (f << half) | (f >> half1)) & mask_odd
            b = (b | (b >> 1) | (b << half) | (b >> half1)) & mask_odd
            f = (f | (f << 1) | (f >> half) | (f << half1)) & mask_even
            b = (b | (b << 1) | (b >> half) | (b << half1)) & mask_even
        else:
            f = (f | (f << 1) | (f >> half) | (f << half1)) & mask_even
            b = (b | (b << 1) | (b >> half) | (b << half1)) & mask_even
            f = (f | (f >> 1) | (f << half) | (f >> half1)) & mask_odd
            b = (b | (b >> 1) | (b << half) | (b >> half1)) & mask_odd
            f = (f | (f << 1) | (f >> half) | (f << half1)) & mask_even
            b = (b | (b << 1) | (b >> half) | (b << half1)) & mask_even
            f = (f | (f >> 1) | (f << half) | (f >> half1)) & mask_odd
            b = (b | (b >> 1) | (b << half) | (b >> half1)) & mask_odd
        return f, b

    def expand1(f, b, p):
        if p == 0:
            return ((f | (f >> 1) | (f << half) | (f >> half1)) & mask_odd,
                    (b | (b >> 1) | (b << half) | (b >> half1)) & mask_odd)
        return ((f | (f << 1) | (f >> half) | (f << half1)) & mask_even,
                (b | (b << 1) | (b >> half) | (b << half1)) & mask_even)

    # Phase 1: dist < md, the sides cannot meet yet; run 4 pairs blind.
    while dist + 8 <= md:
        f0, b0 = fwd, bwd
        fwd, bwd = expand4(fwd, bwd, parity)
        dist += 8
        if fwd == f0 or bwd == b0:
            return -1
        if maybe_corridor(f0, b0):
            return _solve_corridor(chunk, width, s_idx, e_idx)

    while dist < md:
        fwd, bwd = expand1(fwd, bwd, parity)
        parity = 1 - parity
        dist += 2
    if fwd & bwd:
        return dist

    # Phase 2: 4 pairs at a time; on contact rewind and replay pair by
    # pair so the reported distance is exact.
    while True:
        f0, b0, d0, p0 = fwd, bwd, dist, parity
        fwd, bwd = expand4(fwd, bwd, parity)
        dist += 8
        if fwd & bwd:
            fwd, bwd, dist, parity = f0, b0, d0, p0
            for _ in range(4):
                fwd, bwd = expand1(fwd, bwd, parity)
                parity = 1 - parity
                dist += 2
                if fwd & bwd:
                    return dist
            return dist
        if fwd == f0 or bwd == b0:
            return -1
        if maybe_corridor(f0, b0):
            return _solve_corridor(chunk, width, s_idx, e_idx)


def _solve_one(chunk):
    width = chunk.find(10) + 1
    cols = width - 1
    rows = len(chunk) // width
    s_idx = chunk.find(83)
    e_idx = chunk.find(69)
    sr, sc = divmod(s_idx, width)
    er, ec = divmod(e_idx, width)
    md = abs(er - sr) + abs(ec - sc)
    if md == 1:
        return 1

    # A clear straight or L-shaped route is Manhattan-optimal.
    # Slices are built lazily: each branch only pays for what it scans.
    r0, r1 = (sr, er) if sr < er else (er, sr)
    c0, c1 = (sc, ec) if sc < ec else (ec, sc)
    if sr == er:
        if _WALL not in chunk[sr * width + c0:sr * width + c1 + 1]:
            return md
    elif sc == ec:
        if _WALL not in chunk[r0 * width + sc:r1 * width + sc + 1:width]:
            return md
    elif _WALL not in chunk[sr * width + c0:sr * width + c1 + 1]:
        if _WALL not in chunk[r0 * width + ec:r1 * width + ec + 1:width]:
            return md
        if _WALL not in chunk[er * width + c0:er * width + c1 + 1] and (
                _WALL not in chunk[r0 * width + sc:r1 * width + sc + 1:width]):
            return md
    elif _WALL not in chunk[r0 * width + sc:r1 * width + sc + 1:width]:
        if _WALL not in chunk[er * width + c0:er * width + c1 + 1]:
            return md

    # An endpoint walled in on all four sides settles the maze at once.
    def boxed(idx, r, c):
        return ((c == 0 or chunk[idx - 1] == _WALL)
                and (c + 1 == cols or chunk[idx + 1] == _WALL)
                and (r == 0 or chunk[idx - width] == _WALL)
                and (r + 1 == rows or chunk[idx + width] == _WALL))

    if boxed(s_idx, sr, sc) or boxed(e_idx, er, ec):
        return -1

    return _solve_bitset(chunk, width, rows, cols, s_idx, e_idx,
                         sr, sc, er, ec, md)


def solve_batch(data):
    """Solve every blank-line-separated maze in `data`; return answers."""
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
    data = data.strip(b"\n")
    if not data:
        return []
    return [_solve_one(block + b"\n") for block in data.split(b"\n\n") if block]


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    for name in os.listdir(in_dir):
        if not name.endswith(".in"):
            continue
        with open(os.path.join(in_dir, name), "rb") as fh:
            data = fh.read()
        payload = ("\n".join(map(str, solve_batch(data))) + "\n").encode("ascii")
        out_path = os.path.join(out_dir, name[:-3] + ".out")
        try:
            with open(out_path, "wb") as fh:
                fh.write(payload)
        except FileNotFoundError:
            os.makedirs(out_dir, exist_ok=True)
            with open(out_path, "wb") as fh:
                fh.write(payload)


if __name__ == "__main__":
    main()
