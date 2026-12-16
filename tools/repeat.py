"""Does the stated uncertainty hold? Measure the same part several times, each time from other photos.

    python tools/repeat.py atb1_bar-16mm 14 54 pose-a pose-b

The object, radius and height of the part in mm, and the scans of it. The 72 turntable steps of each scan are split
into three groups that share no photo. For each group everything is done again: cameras, scale, surface, dimensions.
Needs obs.txt and part_obs.txt of the scans (tools/table_map.py, tools/part_points.py).
Output: a table, also in data/out/<object>/repeat.txt.
"""
import re
import shutil
import subprocess
import sys

import numpy as np

from table_map import DATA

BUILD = DATA.parent / "build"
GROUPS = 3  # build/dense uses every third step


def group_folder(scan, k):
    """A folder that holds only the observations of every third turntable step."""
    source, folder = DATA / "out" / scan, DATA / "out" / f"{scan}_group{k + 1}"
    folder.mkdir(exist_ok=True)
    for name in ("points.txt", "start.json"):
        shutil.copy(source / name, folder / name)
    for name in ("obs.txt", "part_obs.txt"):  # camera step id u v
        lines = (source / name).read_text().splitlines(keepends=True)
        (folder / name).write_text("".join(line for line in lines if int(line.split()[1]) % GROUPS == k))
    return folder


def read_table(text):
    """What build/measure prints, as {CAD size: (measured from stereo, uncertainty)}. The uncertainty is one standard
    deviation from surface and cameras. The scale is left out: all scans take it from the same checkerboard."""
    number = r"(-?[\d.]+)"
    rows = re.findall(rf"^\D+ {number} +{number} \+- .* stereo +{number}, {number}, {number}$", text, re.M)
    return {float(cad): (float(v), float(np.hypot(float(surface), float(cameras)))) for cad, v, surface, cameras, _ in rows}


def scatter(values, stated):
    """How strongly the values scatter, as a multiple of their stated uncertainty (the Birge ratio). 1 is as stated."""
    w = 1 / np.square(stated)
    mean = (w * values).sum() / w.sum()
    return np.sqrt((w * np.square(values - mean)).sum() / (len(values) - 1))


def measure(obj, scan, radius, height, k):
    def run(program, *args):
        return subprocess.run([BUILD / program, *map(str, args)], check=True, stdout=subprocess.PIPE, text=True).stdout

    folder, photos = group_folder(f"{obj}/{scan}", k), DATA / f"moad/{obj}/{scan}/DSLR"
    run("calibrate", folder)
    run("dense", folder, photos, radius, height, k)
    return read_table(run("measure", folder, DATA / f"moad/{obj}/cad/{obj.split('_', 1)[1]}_cad.stl", photos, k))


if __name__ == "__main__":
    obj, radius, height, *scans = sys.argv[1:]
    with open(DATA / f"out/{obj}/repeat.txt", "w") as out:
        def report(line):
            print(line, flush=True)
            out.write(line + "\n")

        results = []
        for scan in scans:
            for k in range(GROUPS):
                results.append(measure(obj, scan, radius, height, k))
                report(f"{scan}, group {k + 1}:" + "".join(f"  {v:8.3f} +- {u:.3f}" for v, u in results[-1].values()))
        for cad in results[0]:
            v, u = np.array([r[cad] for r in results]).T
            report(f"{cad:g} mm: mean {v.mean():.3f}, standard deviation {v.std(ddof=1):.3f}, stated {u.mean():.3f} mm, "
                   f"scatter / stated {scatter(v, u):.1f}")
