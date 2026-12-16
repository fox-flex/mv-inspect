"""The repeatability test itself: separate photo groups, and a fair comparison with the stated uncertainty."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import repeat

TABLE = """dimension          CAD     measured            difference   faces tilted by   from      uncertainty from surface, cameras, scale
distance         50.00     49.822 +- 0.101 mm    -0.178 *    0.8,  1.2 deg   stereo    0.008, 0.006, 0.050
hole diameter    10.00   not measured: points on only 33 % of the face
distance         10.00      9.983 +- 0.021 mm    -0.017      0.0,  0.0 deg   stereo    0.003, 0.004, 0.010
+- is two standard deviations. * marks differences larger than that.
"""


def test_reads_what_measure_prints():
    assert repeat.read_table(TABLE) == {50: (49.822, 0.01), 10: (9.983, 0.005)}


def test_groups_share_no_photo_and_lose_none(tmp_path, monkeypatch):
    monkeypatch.setattr(repeat, "DATA", tmp_path)
    scan = tmp_path / "out/part/pose-a"
    scan.mkdir(parents=True)
    lines = [f"{c} {s} 7 1.0 2.0" for c in range(1, 6) for s in range(72)]
    for name in ("obs.txt", "part_obs.txt"):
        (scan / name).write_text("\n".join(lines) + "\n")
    for name in ("points.txt", "start.json"):
        (scan / name).write_text("")
    groups = [(repeat.group_folder("part/pose-a", k) / "obs.txt").read_text().splitlines() for k in range(3)]
    assert sorted(sum(groups, [])) == sorted(lines) and [len(g) for g in groups] == [120] * 3


def test_scatter_is_one_for_honest_uncertainties():
    rng = np.random.default_rng(0)
    stated = rng.uniform(0.002, 0.02, 20000)
    assert abs(repeat.scatter(rng.normal(16, stated), stated) - 1) < 0.02
    assert abs(repeat.scatter(rng.normal(16, 3 * stated), stated) - 3) < 0.06
