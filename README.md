# mv-inspect

**Dimensional inspection of real parts from photos, in C++ and Python.** A part stands on a turntable
and is photographed from all sides. The system works out where every camera was, rebuilds the part as
a 3D mesh in millimetres, aligns the mesh with the CAD model, and reports each dimension with its
uncertainty.

```
photos ──► camera poses, scale ──► dense 3D mesh ──► CAD alignment ──► dimensions ± uncertainty
           (turntable pattern,     (multi-view       (ICP, then       (plane and cylinder fits
            bundle adjustment)      stereo)           image edges)     against the nominal size)
```

Work in progress: see [Status](#status) for what exists so far.

## Data

No data was collected for this project.

| Source | What it gives | Licence |
|---|---|---|
| [MOADv2](https://github.com/pgavriel/MOADv2) (NIST, UMass Lowell) | industrial parts with their CAD models; each scan is 360 photos of 24 MP, from 5 cameras at 72 turntable steps | not stated |

MOADv2 states no licence, so its photos are not in this repository. `tools/download.py` gets them from the
dataset's public bucket: 3.4 GB for the two scans used here, written to `data/moad`. The two parts were
picked to be different: a steel bar with flat faces and visible texture, and a white plastic gear with
almost none.

MOADv2 also ships a camera pose for every photo, but those poses are computed, not measured: its 161
scans share five camera files, and each file puts the cameras on perfect circles with turntable steps of
exactly 5°. Here the poses are solved from the photos, and the shipped ones are only the starting point.

## How it works

**1. Turntable map** (`tools/table_map.py`). The turntable is visible in every photo and turns together with
the part, so it is what locates the cameras. All photos are combined into one top-down map of it, and the
map's points (checkerboard corners, scratches, dust) are found again in every photo.

- All 360 photos of both scans are located, the textureless gear as well as the steel bar. The lowest
  camera has about 140 points per photo, the others 576 to 716 (medians).
- On rendered photos, where the true positions are known, the median error is 0.08 to 0.13 px
  (`tests/test_table_map.py`).

Why it is done this way: [docs/decisions.md](docs/decisions.md).

## Run it

```bash
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -r requirements.txt
```
```bash
python3 tools/download.py atb1_bar-16mm/pose-a atb1_gear-large/pose-a
```
```bash
.venv/bin/python tools/table_map.py atb1_bar-16mm/pose-a
```
```bash
.venv/bin/python -m pytest -s tests
```

## Status

- [x] Data
- [x] Turntable map: build it from the photos and find its points in every photo
- [ ] Bundle adjustment in C++, tested on synthetic data with exact ground truth
- [ ] Camera poses and scale of the real scans
- [ ] Dense mesh
- [ ] Mesh to CAD: alignment and deviation map
- [ ] Dimensions with uncertainty
- [ ] Repeatability: a second scan, and separate subsets of the photos
- [ ] Difficult parts: shiny metal, no texture
- [ ] CAD to image: registration from edges
- [ ] Accuracy against scanned ground truth
