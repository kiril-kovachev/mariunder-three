"""Scans the printable STLs for faults that are easy to miss by eye.

    python scan_prints.py                 all the parts in stl/
    python scan_prints.py tail c_hub_L    some of them (or paths to other STLs)

Run it after the generator's "export" step. It needs Python 3 with numpy and scipy, not Fusion.
It looks for:

  OPEN  the mesh isn't closed (a slicer may print it wrong)
  LOOSE the part is in separate pieces that don't touch
  THIN  walls and edges under 1.2 mm (3 lines of a 0.4 mm nozzle)
  GAP   slits and notches up to about 3.5 mm wide: a rib that stops short of the wall it should join,
        a corner left unfilled. Round screw, insert and pin holes are left out

Findings listed in KNOWN are shown with their note; a note starting with "LATER" is a real flaw that is
still to be fixed. Anything else counts as new, and the script then ends with exit code 1: fix it, or add
it to KNOWN with the reason. Positions are car coordinates in mm. All the parts take about 2 minutes.
"""
import collections
import concurrent.futures
import os
import struct
import sys

import numpy as np
from scipy import ndimage, sparse
import scipy.sparse.csgraph

STL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl")
WORKERS = 4
SKIP = {"tyre"}             # TPU tread: its grooves and sipes are meant
THIN_R = 0.62               # half the thinnest wall
GAP_R = 1.85                # half the widest gap
MIN_THIN, MIN_GAP = 3.0, 8.0     # mm3: smaller findings are corners and voxel noise

# part (left and right parts share an entry): [(x0, x1, |y|0, |y|1, z0, z1, note), ...]: findings centred in the box
KNOWN = {
    "battery_clamp": [
        (82, 84, 0, 1, 109, 122, "LATER: only 0.7 mm of wall outside the screw hole in the tongue"),
        (97, 137, 35, 39, 120, 126, "between the hinge arms' gussets and the rail")],
    "floor_brace": [(100, 190, 12, 18, 26, 30, "sharp corners of the X")],
    "floor_front": [(166, 193, 15, 27, 32, 47, "LATER: pockets round the X ribs between the motor saddles")],
    "floor_rear": [
        (138, 141, 9, 46, 82, 87, "LATER: knife edge on top of the front battery saddle"),
        (91, 93, 9, 46, 78, 81, "LATER: knife edge on top of the rear battery saddle"),
        (138, 143, 6, 48, 33, 81, "LATER: 2 mm slot between the front battery saddle and the front wall"),
        (97, 135, 13, 42, 32, 41, "LATER: pockets round the X ribs in the cradle")],
    "front_bulkhead": [(242, 248, 8, 11, 82, 87, "corner under the servo cage")],
    "lower_arm": [(253, 257, 28, 33, 29, 39, "sharp corner where the two legs meet")],
    "rear_housing_lower": [
        (8, 17, 27, 31, 33, 40, "nut slot in the inner lower-link ear"),
        (9, 14, 23, 26, 34, 39, "end of the lower link's bolt hole"),
        (1, 6, 28, 32, 34, 37, "corner between the ear and a screw boss")],
    "rear_housing_upper": [(-8, -1, 29, 33, 54, 63, "nut slot in the inner shock ear")],
    "rear_tower": [
        (76, 80, 3, 20, 70, 79, "nut slots for the tie bolts to the cradle"),
        (74, 77, 23, 29, 49, 57, "sharp corner of a pillar window"),
        (66, 69, 41, 46, 98, 104, "1 mm slot between the outer shock ear and the arm it stands on")],
    "steering_yoke": [
        (296, 299, 0, 1, 50, 54, "0.7 mm between the lower boss and the web"),
        (296, 299, 0, 1, 70, 74, "0.7 mm between the upper boss and the web")],
    "tail": [
        (-50, -47, 8, 23, 112, 122, "tip of a magnet post ahead of the magnet's pocket"),
        (-24, -20, 0, 1, 93, 97, "sharp corner between the sloping plate and the saddle"),
        (-59, -55, 0, 1, 66, 70, "sharp corner between the sloping plate and the bumper"),
        (-56, -45, 10, 14, 74, 83, "sharp corner between a side web and a post")],
}


def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    return np.frombuffer(data[84:], dtype=rec, count=n)["v"].reshape(n, 3, 3).astype(float)


def open_edges(tris):
    """Edges with an odd number of triangles on them (4 on an edge: two corners that only just touch)."""
    count = collections.Counter()
    for t in np.round(tris, 4):
        k = [tuple(p) for p in t]
        for i in range(3):
            count[frozenset((k[i], k[(i + 1) % 3]))] += 1
    return sum(1 for v in count.values() if v % 2)


def pieces(tris):
    """Volumes (cm3) of the mesh's separate pieces, without the closed voids inside them."""
    _, vert = np.unique(np.round(tris.reshape(-1, 3), 4), axis=0, return_inverse=True)
    v = vert.reshape(-1, 3)
    n = v.max() + 1
    links = sparse.coo_matrix((np.ones(2 * len(v)), (np.r_[v[:, 0], v[:, 1]], np.r_[v[:, 1], v[:, 2]])), (n, n))
    k, part = sparse.csgraph.connected_components(links, directed=False)
    vol = np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])) / 6000.0
    vol = np.bincount(part[v[:, 0]], vol, k)
    return sorted((x for x in vol if x > 0), reverse=True)


def voxels(tris, h, pad=8):
    """Solid voxels of size h (parity along z) and the position of the grid's corner."""
    lo = tris.reshape(-1, 3).min(0) - pad * h + 0.0137          # off the grid, so no face lies on voxel centres
    hi = tris.reshape(-1, 3).max(0) + pad * h
    n = np.ceil((hi - lo) / h).astype(int)
    step = np.zeros((n[0], n[1], n[2] + 1), np.int8)
    for a, b, c in (tris - lo) / h - 0.5:
        d = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
        if abs(d) < 1e-9:
            continue
        x0, x1 = int(np.ceil(min(a[0], b[0], c[0]))), int(np.floor(max(a[0], b[0], c[0])))
        y0, y1 = int(np.ceil(min(a[1], b[1], c[1]))), int(np.floor(max(a[1], b[1], c[1])))
        if x1 < x0 or y1 < y0:
            continue
        x, y = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1), indexing="ij")
        u = ((x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (y - a[1])) / d
        v = ((b[0] - a[0]) * (y - a[1]) - (x - a[0]) * (b[1] - a[1])) / d
        m = (u >= 0) & (v >= 0) & (u + v <= 1)
        if m.any():
            z = a[2] + u[m] * (b[2] - a[2]) + v[m] * (c[2] - a[2])
            np.add.at(step, (x[m], y[m], np.clip(np.ceil(z).astype(int), 0, n[2])), 1 if d < 0 else -1)
    return lo, np.cumsum(step, 2)[:, :, :-1] != 0


def dist(mask, h):
    return ndimage.distance_transform_edt(mask, sampling=h)


def narrow(mask, r, h, k):
    """The voxels of mask in places narrower than 2r. A ball of radius r can't reach into an edge or a
    corner either: only what lies more than k * r from the ball's centres counts (1 / sin of half the
    angle, so corners sharper than 70 deg show up at k = 1.75 and sharper than 87 deg at 1.45)."""
    core = dist(mask, h) > r
    return mask & (dist(~core, h) > k * r) if core.any() else mask


def is_hole(cells, size):
    """Round holes: two equal sides, and the corners of the box round them are empty."""
    for ax in range(3):
        a, b = [size[i] for i in range(3) if i != ax]
        if abs(a - b) > 0.75 or max(a, b) > 4.4:
            continue
        seen = cells.any(axis=ax)
        i, j = seen.shape
        c = max(1, round(0.12 * min(i, j)))
        if not (seen[:c, :c].any() or seen[-c:, :c].any() or seen[:c, -c:].any() or seen[-c:, -c:].any()):
            return True
    return False


def findings(mask, lo, h, smallest, holes=False):
    label, _ = ndimage.label(mask, np.ones((3, 3, 3)))
    out = []
    for i, box in enumerate(ndimage.find_objects(label)):
        cells = label[box] == i + 1
        vol = cells.sum() * h ** 3
        a = lo + np.array([s.start for s in box]) * h
        size = np.array(cells.shape) * h
        if vol >= smallest and not (holes and is_hole(cells, size)):
            out.append((vol, a, a + size))
    return sorted(out, key=lambda f: -f[0])


def scan(path):
    tris = read_stl(path)
    size = np.ptp(tris.reshape(-1, 3), 0)
    h = 0.3 if size.prod() < 250e3 else 0.4 if size.prod() < 700e3 else 0.45
    lo, solid = voxels(tris, h)
    out = [("THIN",) + f for f in findings(narrow(solid, THIN_R, h, 1.75), lo, h, MIN_THIN)]
    # the part with every gap up to 6 mm wide filled in: open space inside that is a gap or a notch
    filled = dist(dist(~solid, h) < 3.0, h) > 3.0
    out += [("GAP",) + f for f in findings(narrow(~solid, GAP_R, h, 1.45) & filled, lo, h, MIN_GAP, holes=True)]
    return solid.sum() * h ** 3 / 1000.0, open_edges(tris), pieces(tris), out


def note_for(part, a, b):
    x, y, z = (a + b) / 2
    for x0, x1, y0, y1, z0, z1, note in KNOWN.get(part[:-2] if part[-2:] in ("_L", "_R") else part, ()):
        if x0 <= x <= x1 and y0 <= abs(y) <= y1 and z0 <= z <= z1:
            return note
    return None


def main(args):
    paths = [p if p.lower().endswith(".stl") else os.path.join(STL_DIR, p + ".stl") for p in args] or \
            [os.path.join(STL_DIR, f) for f in sorted(os.listdir(STL_DIR)) if f[:-4] not in SKIP and f.endswith(".stl")]
    new = later = 0
    with concurrent.futures.ProcessPoolExecutor(min(WORKERS, len(paths))) as pool:
        for path, (vol, edges, lumps, found) in zip(paths, pool.map(scan, paths)):
            part = os.path.basename(path)[:-4]
            print("%-20s %6.1f cm3  %s" % (part, vol, "clean" if not (edges or found or len(lumps) > 1) else ""), flush=True)
            if edges:
                new += 1
                print("   OPEN  %d edges  <- NEW" % edges)
            if len(lumps) > 1:
                new += 1
                print("   LOOSE %d pieces: %s cm3  <- NEW" % (len(lumps), ", ".join("%.1f" % p for p in lumps)))
            for kind, v, a, b in found:
                note = note_for(part, a, b)
                new += note is None
                later += bool(note) and note.startswith("LATER")
                print("   %-4s %6.1f mm3  x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f  %s" %
                      (kind, v, a[0], b[0], a[1], b[1], a[2], b[2], "(%s)" % note if note else "<- NEW"))
    print("%d new finding%s, %d left for later" % (new, "" if new == 1 else "s", later))
    return 1 if new else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
