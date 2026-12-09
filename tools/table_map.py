"""Build one top-down map of the turntable from all photos of a scan, and find its points in every photo.

    python tools/table_map.py atb1_bar-16mm/pose-a

The turntable is flat, so a homography takes the map to any photo. The map starts as one photo seen from
above, then grows and sharpens in rounds:

    find map patches in each photo -> fit the photo's homography -> average all photos into a new map

Only the turntable is used (checkerboard ring, scratches, dust), never the part, so a part without any
texture works just as well. Output in data/out/<scan>:

    table.png    the map
    points.txt   id x y corner: position on the turntable in mm, and 1 for the checkerboard's corners
    obs.txt      camera step id u v: where each point is in each photo, in pixels
    start.json   the shipped poses in this project's format, as the start for the bundle adjustment
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

DATA = Path(__file__).resolve().parent.parent / "data"
W, H = 6000, 4000             # photo size
MM_PER_UNIT = 91.5            # rough scale of the shipped poses; the real scale is solved later
PX, RADIUS = 0.15, 306        # map: mm per pixel, turntable radius in mm
N = int(2 * RADIUS / PX)
PART = 45                     # mm around the centre where no points are taken: the part stands there
RING = 230                    # mm from the centre to the checkerboard ring
MAP_TO_MM = np.array([[PX, 0, -RADIUS], [0, -PX, RADIUS], [0, 0, 1]])  # map pixel -> x, y on the turntable
WEIGHT = {1: 0.03, 2: 0.27, 3: 0.61, 4: 0.89, 5: 1.0}  # sin^2 of the camera's height angle: flat views are blurry
PATCH = 60                    # half size of a matched patch, in photo pixels
OFF_PLANE = {1: 8, 2: 4, 3: 3, 4: 2, 5: 2}  # pixels a point may miss the homography by: the table is not quite flat,
                                            # and the lower the camera, the more a small height error shifts the pixel


def shipped_rig(scan):
    """Shipped camera matrix and lens distortion, and per photo the homography map pixel -> undistorted pixel."""
    rig = json.loads((DATA / f"moad/{scan}/transforms.json").read_text())
    K = np.array([[rig["fl_x"], 0, rig["cx"]], [0, rig["fl_y"], rig["cy"]], [0, 0, 1]])
    lens = np.array([rig["k1"], 0, 0, 0])  # OpenCV order: k1 k2 p1 p2
    homs = {}
    for frame in rig["frames"]:
        T = np.linalg.inv(np.array(frame["transform_matrix"]) @ np.diag([1, -1, -1, 1]))  # table -> camera
        T[:3, 3] *= MM_PER_UNIT
        homs[frame["camera_id"], frame["position_deg"] // 5] = K @ T[:3, [0, 1, 3]] @ MAP_TO_MM
    return K, lens, homs


def start_rig(scan):
    """The shipped poses as five cameras and 72 turntable motions (src/mv_inspect.hpp explains the format)."""
    rig = json.loads((DATA / f"moad/{scan}/transforms.json").read_text())
    T = {}  # table -> camera
    for f in rig["frames"]:
        T[f["camera_id"], f["position_deg"] // 5] = np.linalg.inv(np.array(f["transform_matrix"]) @ np.diag([1, -1, -1, 1]))

    def pose(M):
        return [*cv2.Rodrigues(M[:3, :3])[0][:, 0], *(M[:3, 3] * MM_PER_UNIT)]

    # Half a pixel: MOADv2 counts pixels from their corner, OpenCV and this project from their centre.
    lens = [rig["fl_x"], rig["cx"] - 0.5, rig["cy"] - 0.5, rig["k1"], 0]
    return {"lens": [lens] * 5, "camera": [pose(T[c, 0]) for c in range(1, 6)],
            "step": [pose(np.linalg.inv(T[1, 0]) @ T[1, s]) for s in range(72)], "shake": [[[0, 0]] * 72] * 5}


def project(K, lens, hom, pts):
    """Map pixels -> photo pixels, lens distortion included."""
    centre = K[:2, 2]
    d = cv2.perspectiveTransform(pts[None], hom)[0] - centre
    return centre + d * (1 + lens[0] * (d ** 2).sum(1, keepdims=True) / K[0, 0] ** 2)


def load_photo(scan, photo):
    return cv2.imread(str(DATA / f"moad/{scan}/DSLR/cam{photo[0]}_{photo[1] * 5:03d}_img.jpg"), cv2.IMREAD_GRAYSCALE)


def add_up(scan, K, lens, homs, old):
    """Weighted sum of the photos seen from above. Pixels unlike the old map (the part, its shadow) are left out."""
    cv2.setNumThreads(1)
    straighten = cv2.initUndistortRectifyMap(K, lens, None, K, (W, H), cv2.CV_16SC2)
    total, weight = np.zeros((N, N), np.float32), np.zeros((N, N), np.float32)
    for photo, hom in homs.items():
        flat = cv2.remap(load_photo(scan, photo), *straighten, cv2.INTER_LINEAR)
        top = cv2.warpPerspective(flat, hom, (N, N), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        ok = top > 0
        if old is not None:
            ok &= (old == 0) | (cv2.absdiff(top, old) < 40)
        w = np.float32(WEIGHT[photo[0]]) * ok
        total += w * top
        weight += w
    return total, weight


def checker_corners(table):
    """The checkerboard's corners in map pixels: saddle points, where dark and light squares meet crosswise."""
    g = cv2.GaussianBlur(table.astype(np.float32), (0, 0), 6)
    xx, yy, xy = (cv2.Sobel(g, cv2.CV_32F, dx, dy, ksize=3) for dx, dy in ((2, 0), (0, 2), (1, 1)))
    saddle = xy * xy - xx * yy
    y, x = np.nonzero((saddle == cv2.dilate(saddle, np.ones((61, 61)))) & (saddle > 0.05 * saddle.max()))
    r = np.hypot(x - N / 2, y - N / 2) * PX
    on_ring = (r > RING) & (r < RADIUS - 11)
    pts = np.stack([x, y], 1)[on_ring].astype(np.float32)
    stop = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.001)
    return cv2.cornerSubPix(table, pts, (12, 12), (-1, -1), stop).astype(np.float64)


def find_points(table, cell):
    """The best point to track in every cell x cell mm square of the map, in map pixels."""
    g = table.astype(np.float32)
    g -= cv2.blur(g, (201, 201))
    g /= np.sqrt(np.maximum(cv2.blur(g * g, (401, 401)), 1))  # even contrast: dust counts as much as the ring
    corner = cv2.cornerMinEigenVal(cv2.GaussianBlur(g, (0, 0), 1), 9)
    corner[cv2.erode((table > 0).astype(np.uint8), np.ones((121, 121))) == 0] = 0  # patch must fit the map
    y, x = np.ogrid[:N, :N]
    r = np.hypot(x - N / 2, y - N / 2) * PX
    corner[(r < PART) | (r > RADIUS - 11)] = 0  # not on the part, and not reaching over the turntable's rim
    n = int(cell / PX)
    pts = []
    for y in range(0, N - n, n):
        for x in range(0, N - n, n):
            _, best, _, (dx, dy) = cv2.minMaxLoc(corner[y:y + n, x:x + n])
            if best > 0:
                pts.append((x + dx, y + dy))
    return np.array(pts, np.float64)


def fixed_both_ways(patch):
    """False for a patch with only a straight edge in it: such a patch can slide along the edge."""
    gx, gy = (g.astype(np.float32) for g in cv2.spatialGradient(patch))
    a, b, c = (gx * gx).sum(), (gx * gy).sum(), (gy * gy).sum()
    weakest = (a + c - np.hypot(a - c, 2 * b)) / 2  # gradient energy along the direction with the least of it
    return weakest > 0.05 * (a + c)


def peak(score):
    """Position of the maximum of a score image to a fraction of a pixel (parabola through its neighbours)."""
    _, best, _, (x, y) = cv2.minMaxLoc(score)
    if not (0 < x < score.shape[1] - 1 and 0 < y < score.shape[0] - 1):
        return 0, 0, 0
    l, r, u, d = score[y, x - 1], score[y, x + 1], score[y - 1, x], score[y + 1, x]
    return x + (l - r) / (2 * (l + r - 2 * best)), y + (u - d) / (2 * (u + d - 2 * best)), best


def match(scan, K, lens, homs, table, pts, search):
    """Find the map points in photos, starting from rough homographies.

    Each patch of the map is warped to how the photo should see it and searched within +-search pixels.
    Returns per photo: refined homography, point ids and their pixels (only points that agree with it).
    """
    cv2.setNumThreads(1)
    square = np.array([[-50.0, -50], [50, -50], [50, 50], [-50, 50]])
    m = PATCH + search + 1
    found = {}
    for photo, hom in homs.items():
        img = load_photo(scan, photo)
        uv = project(K, lens, hom, pts)
        corners = np.stack([project(K, lens, hom, pts + s) for s in square], 1)
        ids, pix = [], []
        for i in np.nonzero((uv > m).all(1) & (uv < [W - m, H - m]).all(1))[0]:
            x, y = np.round(uv[i]).astype(int)
            local = cv2.getPerspectiveTransform((pts[i] + square).astype(np.float32),
                                                (corners[i] - [x - PATCH, y - PATCH]).astype(np.float32))
            patch = cv2.warpPerspective(table, local, (2 * PATCH + 1, 2 * PATCH + 1))
            if not fixed_both_ways(patch):
                continue
            window = img[y - m + 1:y + m, x - m + 1:x + m]
            px, py, ncc = peak(cv2.matchTemplate(window, patch, cv2.TM_CCOEFF_NORMED))
            if ncc > 0.6:
                ids.append(i)
                pix.append(uv[i] + [px - search, py - search])  # the patch sits at uv, not at the rounded x, y
        if len(ids) < 30:
            continue
        ids, pix = np.array(ids), np.array(pix)
        flat = cv2.undistortPoints(pix[:, None], K, lens, P=K)[:, 0]
        hom, good = cv2.findHomography(pts[ids], flat, cv2.USAC_MAGSAC, OFF_PLANE[photo[0]])
        good = good[:, 0] == 1
        if good.sum() >= 30:
            found[photo] = hom, ids[good], pix[good]
    return found


def parallel(work, scan, K, lens, homs, *args):
    """Split the photos between processes."""
    items = list(homs.items())
    with ProcessPoolExecutor(10) as pool:
        jobs = [pool.submit(work, scan, K, lens, dict(items[i::10]), *args) for i in range(min(10, len(items)))]
        return [job.result() for job in jobs]


def build_map(scan, K, lens, homs, old=None):
    """Average of the photos seen from above, 0 where there is no data."""
    parts = parallel(add_up, scan, K, lens, homs, old)
    total, weight = sum(p[0] for p in parts), sum(p[1] for p in parts)
    return np.where(weight > 0.02, total / np.maximum(weight, 0.02), 0).round().astype(np.uint8)


def table_map(scan):
    """Returns the map, its points (map pixels), how many of these are checkerboard corners (they come first), and
    per photo: homography, point ids, pixels."""
    K, lens, shipped = shipped_rig(scan)

    def find(table, cell, search, start, corners=np.zeros((0, 2))):
        pts = np.concatenate([corners, find_points(table, cell)])
        found = {p: f for part in parallel(match, scan, K, lens, start, table, pts, search) for p, f in part.items()}
        print(f"{len(pts)} map points, found in {len(found)} of {len(start)} photos", flush=True)
        return pts, found

    def homs(found):
        return {p: f[0] for p, f in found.items()}

    # 1. The first map is a single photo of the centre from high up. All cameras but the lowest can use it.
    table = build_map(scan, K, lens, {(4, 0): shipped[4, 0]})
    _, found = find(table, 25, 120, {p: h for p, h in shipped.items() if p[0] > 1})
    # 2. Camera 1 looks almost along the turntable and only sees the ring well, which is mapped by now. Its best
    #    photo is enough: the table turns the same way for every camera, so camera 2 predicts the other steps.
    table = build_map(scan, K, lens, homs(found))
    _, low = find(table, 12, 120, {(1, s): shipped[1, s] for s in range(0, 72, 6)})
    best = max(low, key=lambda p: len(low[p][1]))[1]
    turn = low[1, best][0] @ np.linalg.inv(found[2, best][0])
    _, low = find(table, 12, 20, {(1, s): turn @ found[2, s][0] for s in range(72)})
    # 3. All photos make the final map, and more points are found with a small search.
    table = build_map(scan, K, lens, homs(found | low), table)
    corners = checker_corners(table)
    pts, found = find(table, 12, 16, homs(found | low), corners)
    return table, pts, len(corners), found


if __name__ == "__main__":
    scan = sys.argv[1]
    table, pts, n_corners, found = table_map(scan)
    out = DATA / "out" / scan
    out.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out / "table.png"), table)
    xy = np.c_[pts, np.ones(len(pts))] @ MAP_TO_MM[:2].T
    ids = np.arange(len(pts))
    np.savetxt(out / "points.txt", np.c_[ids, xy, ids < n_corners], fmt="%d %.4f %.4f %d")
    (out / "start.json").write_text(json.dumps(start_rig(scan)))
    rows = [np.c_[np.full((len(ids), 2), photo), ids, pix] for photo, (_, ids, pix) in sorted(found.items())]
    np.savetxt(out / "obs.txt", np.concatenate(rows), fmt="%d %d %d %.3f %.3f")
    for c in range(1, 6):
        n = [len(ids) for (camera, _), (_, ids, _) in found.items() if camera == c]
        print(f"camera {c}: {len(n)} of 72 photos, {np.median(n):.0f} points per photo")
