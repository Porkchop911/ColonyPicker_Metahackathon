"""Finding the needle tip in the overhead camera.

Shared by `colony_pick.py` (over the agar), `well_tour.py` (over the plate) and the offline replay in
`test_colony_pick.py`, which is why it is a module of its own: all three must trace the needle the same way.

`ALONG` is tied to the camera. The default is the 4K overhead of the current rig; the saved frames from
the older 1080p camera need `needle_trace.ALONG = 1.0`.
"""

import cv2
import numpy as np

GAP_ROWS = 40
BLOB_TH, BLOB_GROW, BLOB_D = 25, 15, 45  # colony: this much over the median, grown by this (its halo); needle there reads over BLOB_D
SHADOW = False  # room light off (11-04): no arm shadow, and the needle reads darker than the agar
NEEDLE_TH = 0.2  # of th, on the shadow-free difference (replay on the 11-03 shadow frames)
ALONG = 0.5  # overhead rows per mm of needle, new camera vs the old one the rows below were tuned on: 8 mm of height is
             # 19 rows now (23 deg from vertical at 4K), 38 then (50 deg at 1080p); px/mm across the needle stayed ~6


DISH_ROI = (452, 788, 1883, 2219)  # rows, columns of the dish in the overhead (fourth plate, 11-04)


def bg_like(frame, bgs):
    """The background moved onto the frame: the whole view shifts ~1.8 rows when the arm reaches out (table flex, 11-04)
    and the dish edges then read as a needle in the difference; the trace ran off along the rim."""
    y0, y1, x0, x1 = DISH_ROI
    a_, b_ = (cv2.cvtColor(i[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY).astype(np.float32) for i in (bgs, frame))
    (dx, dy), _ = cv2.phaseCorrelate(a_, b_, cv2.createHanningWindow((x1 - x0, y1 - y0), cv2.CV_32F))
    if max(abs(dx), abs(dy)) > 6:  # the needle won the correlation
        return bgs
    return cv2.warpAffine(bgs, np.float32([[1, 0, dx], [0, 1, dy]]), bgs.shape[1::-1])


def follow_tip(frame, bgs, guess, th=35, up=260, down=200, half=120, path=False, along=None):
    """Needle tip by following the needle: brightness-matched difference to the background (exposure drifts with the
    daylight), the needle's column in the rows well above the guess, then row by row down while the needle continues
    (column allowed to drift 2 px a row for its slant). The 'lowest changed blob' picked dish-rim glints and box junk
    out at the dish, in both views (2026-11-02)."""
    along = ALONG if along is None else along  # the side camera passes 1: its rows did not change
    H, W = frame.shape[:2]
    x0, x1 = max(int(guess[0]) - half, 0), min(int(guess[0]) + half, W)
    y0, y1 = max(int(guess[1] - up * along), 0), min(int(guess[1] + down * along), H)
    f, b = frame[y0:y1, x0:x1].astype(float), bgs[y0:y1, x0:x1].astype(float)
    f *= np.median(b, axis=(0, 1)) / np.maximum(np.median(f, axis=(0, 1)), 1)
    if along < 1:  # overhead lamps: the arm's shadow sweeps the dish (11-03 night). Its edge is a step along a row, the
        raw = (f - b).mean(axis=2)  # needle a thin line: a wide median along the row keeps the step, loses the line
        pad = np.pad(raw, ((0, 0), (20, 20)), mode='edge')
        d = raw - np.median(np.lib.stride_tricks.sliding_window_view(pad, 41, axis=1), axis=-1)
        strength = d if SHADOW else np.abs(d)
        if not SHADOW:  # 11-04: a colony's edge never quite cancels and the trace ran from the tip into it; a needle over a colony is far stronger
            g_ = b.mean(axis=2)
            blob = cv2.dilate((g_ > np.median(g_) + BLOB_TH).astype(np.uint8), np.ones((BLOB_GROW, BLOB_GROW), np.uint8)) > 0
            blob[:max(int(guess[1] - 80 * along) - y0, 20)] = False  # up there the bright thing is the paper, and the needle is found on it
            strength = np.where(blob & (strength < BLOB_D), 0, strength)
        d = strength > th * NEEDLE_TH  # brighter only under the room light: the needle's thin shadow carries on past the tip
    else:
        d = np.abs(f - b).max(axis=2) > th
    top_rows = d[: max(int(guess[1] - 80 * along) - y0, 20)]
    col = np.convolve(top_rows.sum(axis=0), np.ones(5), 'same')
    if col.max() < 0.3 * top_rows.shape[0] * 5:
        return None
    cx, gap, last, trace = float(np.argmax(col)), 0, None, []
    for r_ in range(d.shape[0]):
        lo, hi = int(cx) - 4, int(cx) + 5
        seg = np.nonzero(d[r_, max(lo, 0):hi])[0]
        if len(seg):
            cx = max(lo, 0) + seg.mean(); last, gap = (cx, r_), 0
            trace.append((x0 + cx, y0 + r_))
        elif last is not None:
            gap += 1
            if gap > GAP_ROWS * along:  # bridges the dark band, which vanishes against the black mat (6 stopped at the band)
                break
    if path:
        return trace
    return None if last is None else (float(x0 + last[0]), float(y0 + last[1]))


def dark_tip(frame, bgs, guess, th=12, half=110, up=130, down=70):
    """Lowest point of the whole dark needle against the background: a third tip reading. The traces run down one edge of
    the wide needle and leave it at a colony; this one needs the needle darker than the agar (room light off, 11-04)."""
    x0, x1, y0, y1 = int(guess[0]) - half, int(guess[0]) + half, int(guess[1]) - up, int(guess[1]) + down
    f, b = frame[y0:y1, x0:x1].astype(float), bgs[y0:y1, x0:x1].astype(float)
    f *= np.median(b, axis=(0, 1)) / np.maximum(np.median(f, axis=(0, 1)), 1)
    raw = (f - b).mean(axis=2)
    g_ = b.mean(axis=2)
    blob = cv2.dilate((g_ > np.median(g_) + BLOB_TH).astype(np.uint8), np.ones((BLOB_GROW, BLOB_GROW), np.uint8)) > 0
    blob[:up - 60] = False  # the paper up there
    m = cv2.morphologyEx(((raw < -th) & ~(blob & (raw > -BLOB_D))).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))  # colony edges never cancel
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 21)))  # across the bright ring
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    top = [i for i in range(1, n) if st[i, 1] <= 2]  # it comes in from above
    if not top:
        return None
    ys, xs = np.nonzero(lab == max(top, key=lambda k: st[k, 4]))
    return x0 + float(xs[ys >= ys.max() - 1].mean()), y0 + float(ys.max())


def mirror_tip(frame, bgs, trace, reach=480):
    """Overhead tip and its mirror image in the wet agar, along the traced needle line: (tip px, mirror-tip px or None)
    or None.
    The agar point straight under the tip is their midpoint and their gap is 2x the parallax of the height, so neither
    needs the camera model. Ridge (thin line brighter than 6 px either side) of the brighter-than-background difference:
    colonies cancel against the background and are too wide to be ridges. The needle reads > 15, the mirror 7-40."""
    if trace is None or len(trace) < 30 * ALONG:
        return None
    pts = np.array(trace[:-5], np.float32)
    vx, vy, lx, ly = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
    xat = lambda y: lx + (y - ly) * vx / vy
    H, W = frame.shape[:2]
    y0 = int(trace[0][1])
    y1 = min(y0 + int(reach * ALONG), H - 3)
    xa, xb = int(min(xat(y0), xat(y1))) - 20, int(max(xat(y0), xat(y1))) + 21
    if xa < 0 or xb > W or y1 - y0 < 60 * ALONG:
        return None
    f, b = frame[y0:y1, xa:xb].astype(float), bgs[y0:y1, xa:xb].astype(float)
    f *= np.median(b, axis=(0, 1)) / np.maximum(np.median(f, axis=(0, 1)), 1)
    d = cv2.GaussianBlur((f - b).max(axis=2), (5, 5), 0)
    r = d - 0.5 * (np.roll(d, 6, axis=1) + np.roll(d, -6, axis=1))
    p = np.array([r[i, int(xat(y0 + i)) - xa - 5:int(xat(y0 + i)) - xa + 6].max() for i in range(y1 - y0)])
    runs = []  # strong runs (gaps < 6 rows bridged)
    for i in np.nonzero(p > 15)[0]:
        if runs and i - runs[-1][1] < 6 * ALONG:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    groups = []  # runs >= 12 rows (colony-edge residue is <= 10), joined over gaps < 25 rows (the dark band, the dish rim
    for q in (q for q in runs if q[1] - q[0] >= 12 * ALONG):  # line); the needle is the longest group. The mirror starts >= 50 px
        if groups and q[0] - groups[-1][1] < 25 * ALONG:       # under the tip at 8 mm (2x parallax), so it stays apart
            groups[-1][1] = q[1]
        else:
            groups.append(list(q))
    if not groups:
        return None
    tip = max(groups, key=lambda q: q[1] - q[0])[1]
    # in dim light the last ~10 px of the needle read only as an edge (one side +, one side -), not a ridge: follow
    # the absolute difference down, at most 20 rows (colony 5 miss, 17:50 2026-11-02: tip read 10 px short)
    ad = cv2.GaussianBlur(np.abs(f - b).mean(axis=2), (5, 5), 0)
    xc = int(xat(y0 + tip)) - xa
    tail = int(20 * ALONG)
    noise = np.median(np.hstack([ad[tip:tip + tail, max(xc - 18, 0):xc - 11], ad[tip:tip + tail, xc + 12:xc + 19]]))
    for _ in range(tail):  # needle edge 5-9 over agar noise 1-3 (dim); daylight noise 5-6 stops it at once
        i = tip + 1
        if i >= len(p) or ad[i, int(xat(y0 + i)) - xa - 5:int(xat(y0 + i)) - xa + 6].max() < max(5, 2 * noise + 2):
            break
        tip = i
    tip_px = (float(xat(y0 + tip)), float(y0 + tip))
    span = int(24 * ALONG)
    for i in range(tip + int(8 * ALONG), len(p) - span):  # mirror tip: first 24 rows with >= 16 faint ridge hits, starting on one
        if p[i] > 7 and (p[i:i + span] > 7).sum() >= 2 * span // 3:  # (colony-edge residue: ~10 rows)
            return tip_px, (float(xat(y0 + i)), float(y0 + i))
    return tip_px, None
