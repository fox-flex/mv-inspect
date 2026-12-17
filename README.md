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

## Results

| | |
|---|---|
| steel bar, 16 x 10 mm | **16.020 ± 0.033 mm** and **9.983 ± 0.021 mm**. Six separate measurements agree to 0.003 mm (standard deviation) |
| shiny steel rod | two independent methods agree to 0.004 mm: 15.891 and 15.895 mm |
| white plastic gear without texture | seven sizes from the CAD model's edges in the photos, for example the hub: **34.842 ± 0.086 mm** |
| benchmark with precise 3D scans | mean error **0.31 and 0.37 mm** at 0.21 mm per pixel: better than two published methods, not as good as OpenMVS |
| made-up parts with known sizes | sizes found to 0.004 mm |

± is two standard deviations. All numbers in this file come from one run of the commands [below](#run-it). What the method cannot
do is listed under [Limits](#limits).

## Data

No data was collected for this project.

| Source | What it gives | Licence |
|---|---|---|
| [MOADv2](https://github.com/pgavriel/MOADv2) (NIST, UMass Lowell) | industrial parts with their CAD models; each scan is 360 photos of 24 MP, from 5 cameras at 72 turntable steps | not stated |
| [DTU](https://roboimagedata.compute.dtu.dk/?page_id=36) (Technical University of Denmark) | objects with precise 3D scans, 49 photos each with known cameras | free, the paper has to be cited |

MOADv2 states no licence, so its photos are not in this repository. `tools/download.py` gets them from the
dataset's public bucket: 6.8 GB for the four scans used here, written to `data/moad`. The parts were picked
to be different: a steel bar with flat faces and visible texture, a white plastic gear with almost none, and
a shiny steel rod (section 8). The bar was scanned twice; the second scan is used in section 7.

MOADv2 also ships a camera pose for every photo, but those poses are computed, not measured: its 161
scans share five camera files, and each file puts the cameras on perfect circles with turntable steps of
exactly 5°. Here the poses are solved from the photos, and the shipped ones are only the starting point.

The comparison with 3D scans (section 11) uses two objects of the DTU benchmark: R. Jensen, A. Dahl, G. Vogiatzis, E. Tola,
H. Aanæs, *Large Scale Multi-view Stereopsis Evaluation*, CVPR 2014.

## How it works

**1. Turntable map** (`tools/table_map.py`). The turntable is visible in every photo and turns together with
the part, so it is what locates the cameras. All photos are combined into one top-down map of it, and the
map's points (checkerboard corners, scratches, dust) are found again in every photo.

- All 360 photos of both scans are located, the textureless gear as well as the steel bar. The lowest
  camera has about 150 points per photo, the others 574 to 754 (medians).
- On rendered photos, where the true positions are known, the median error is 0.08 to 0.13 px
  (`tests/test_table_map.py`).

**2. Bundle adjustment** (`src/bundle.cpp`). Finds the lenses, camera poses, turntable motion and 3D points that
together explain all found points best: 5 cameras, 72 turntable positions and a small image shift per photo.

- Tested on a made-up rig where every answer is known, with the flaws of the real one: imperfect lenses, shaking
  cameras, wrong matches. On new points at the part, the start values are 76-164 px off, depending on the camera;
  after the solve it is 0.11 px or less in 95 % of the photos (`tests/test_bundle.cpp`).
- The turntable alone is enough for four of the five cameras. The one looking straight down also needs some
  points above it, for example texture on a part.
- Solving 158,000 observations takes about 3 seconds on an Apple M4 Pro.

**3. Real scans** (`apps/calibrate.cpp`). Solves both scans and sets the scale, taking the squares of the
turntable's checkerboard as 1 inch. `tools/part_points.py` follows the texture on the steel bar through the photos,
which completes the calibration of the top camera and gives independent checks.

| | steel bar | gear |
|---|---|---|
| typical error with the shipped poses, cameras 1 to 5 | 41, 43, 57, 53, 68 px | 42, 42, 58, 51, 70 px |
| typical error after the solve | 0.61, 0.25, 0.23, 0.15, 0.20 px | 0.59, 0.23, 0.23, 0.14, 0.21 px |
| scale check: cross-section of the bar (CAD: 16 x 10 mm) | **16.01 x 10.02 mm** | |
| camera check: height of the same point from two cameras alone | within 0.43 % | no texture |

The bar's height comes out as 49.82 mm, against 50 mm in the CAD model. It was probably cut to length by hand, so
it is not used to check the scale.

**4. Dense mesh** (`src/stereo.cpp`, `apps/dense.cpp`, `tools/mesh.py`). PatchMatch stereo, written for this project:
every pixel of 120 photos gets a depth and a surface direction by comparing it with eight photos from other
directions. Depths that at least three other photos confirm are joined into a cloud, and Poisson reconstruction
turns the cloud into a mesh.

- On made-up photos with known depths, 99 % of a block's pixels get a depth, with a median error of 0.014 mm. The
  joined cloud is within 0.003 mm (median) and 0.08 mm (95 %) of the true surface (`tests/test_stereo.cpp`).
- **Steel bar:** complete except for the underside, including the small chamfers around its top edge.
- **Gear:** teeth, rims and bore only. Its smooth white faces have no texture to match, and they are left open
  instead of being filled with a guess.
- One to two minutes per scan on an Apple M4 Pro, without a GPU.

**4b. The same with OpenMVS** (`tools/openmvs.py`). Hands the same 120 photos and camera poses to
[OpenMVS](https://github.com/cdcseacave/openMVS), an established open-source program, as an alternative and as an
independent check of the code above.

| | own code | OpenMVS 2.4 |
|---|---|---|
| steel bar | 1 min, 2,697 mm² of surface | 5 min, 2,576 mm² |
| gear | 2 min, 3,385 mm², smooth faces left open | 5 min, 5,842 mm², smooth faces closed |

On the bar both find the same shape. OpenMVS gives a smoother mesh, the own code keeps the edges sharper. On the
gear OpenMVS closes the faces without texture, but that surface is a guess and not a measurement.

**5. Mesh against CAD** (`src/align.cpp`, `tools/deviation.py`). Lines each mesh up with the CAD model, using the ICP of
[surface-align](https://github.com/fox-flex/surface-align), and compares them in both directions: how far is the mesh from
the CAD surface, and how much of the CAD surface does it cover?

![Deviation from the CAD model](docs/deviation.png)

| distance to the CAD surface: median / 90 % (share covered within 0.2 mm) | steel bar | gear |
|---|---|---|
| own code | **0.021 / 0.116 mm (94 %)** | 0.215 / 0.631 mm (19 %) |
| OpenMVS | 0.050 / 0.186 mm (88 %) | 0.364 / 1.185 mm (24 %) |
| detailed mesh of MOADv2, made for simulation | 0.443 / 1.347 mm (28 %) | 0.432 / 2.704 mm (19 %) |

- **The bar itself differs from its CAD model.** Its top face slopes by about 1.1° (0.3 mm over the 16 mm side), and two
  of its long edges are bevelled. Our code and OpenMVS both find this, independently of each other.
- **The gear shows the limit of dense stereo.** Its faces have no texture, and its teeth are as wide as the 1.6 mm
  patches that are compared: the gaps between them fit the CAD model, but the tips come out over a millimetre too low.

**6. Dimensions with uncertainty** (`src/features.cpp`, `apps/measure.cpp`). The CAD model says which faces there are.
Each one is fitted to the measured points that belong to it, and distances and diameters follow from the fits.

| steel bar | CAD | measured (± two standard deviations) | difference |
|---|---|---|---|
| width | 16 mm | **16.020 ± 0.033 mm** | +0.020 mm |
| thickness | 10 mm | **9.983 ± 0.021 mm** | -0.017 mm |
| height, from the turntable to the middle of the top | 50 mm | **49.821 ± 0.142 mm** | -0.179 mm, more than the uncertainty |

- The uncertainty has four sources: the surface points, the solved cameras, the scale (0.1 % of the length) and, for
  heights, the turntable under the part, which no camera sees (section 10). The last two dominate.
- On a made-up part with known sizes, 94 % of 240 errors are within the stated uncertainty (`tests/test_features.cpp`).
- The gear gets no numbers from its surface. Less than half of each face was measured, and the program refuses to guess.

**7. Repeatability** (`tools/repeat.py`). Does the stated uncertainty hold? In the second scan the bar stands upside
down. Both scans are split into three groups that share no photo, and for each group everything is solved and measured
again, starting with the cameras.

| steel bar, six measurements | height | width | thickness |
|---|---|---|---|
| mean | 49.826 mm | 16.019 mm | 9.984 mm |
| standard deviation | **0.007 mm** | **0.002 mm** | **0.003 mm** |
| stated, from surface and cameras | 0.009 mm | 0.004 mm | 0.004 mm |

- The results scatter 0.6 to 0.8 times as much as stated, so the uncertainty is not too optimistic.
- The scale and the turntable are not tested by this. Every scan uses the same ones, so their errors repeat as well.
- **Both ends of the bar are cut about 1° off square.** The upper end is measured directly, the lower one shows as a
  lean of the whole bar. The second scan swaps the two ends and finds the same: 0.8° and 1.1° in the first scan, 1.0°
  and 1.1° in the second.

**8. Difficult parts** (`src/outline.cpp`). Stereo needs texture that turns with the part. The rod has reflections that
stay in place while it turns, and the gear has no texture at all. But both have an outline, and a line of sight that just
passes the outline touches the surface. So all outlines together give thousands of points around the part, without
any texture.

| diameter | CAD | from the surface (stereo) | from the outlines |
|---|---|---|---|
| steel rod | 16 mm | **15.891 ± 0.037 mm** | **15.895 ± 0.060 mm** |
| gear, hub | 35 mm | not enough points | **34.840 ± 0.086 mm** |
| gear, across the teeth | 62 mm | not enough points | **61.759 ± 0.134 mm** |

- **Two independent methods agree on the rod to 0.004 mm.** It is 0.11 mm thinner than its CAD model, which is just
  within the usual tolerance for drawn steel (h11). 16 % of its stereo points are false and lie inside the metal, against
  1 % for the bar, but the fit leaves them out.
- **Where exactly is an edge?** Cameras do not store light linearly, so bright things look larger than they are. The
  correction is found on the checkerboard of the turntable. On a made-up cylinder of 35 mm it takes the error from 0.07 mm
  to 0.003 mm (`tests/test_outline.cpp`).

**9. The CAD model in the photos** (`src/edges.cpp`). Registers the CAD model directly to the photos, by its edges. For
every photo the program works out which edges of the model form its outline, finds them in the photo, and solves for the
position of the part and for how far each of its faces is from where the CAD model has it. So one fit gives all sizes.

| gear | CAD | measured |
|---|---|---|
| across the teeth | 62 mm | 61.698 ± 0.156 mm |
| between the teeth | 57.51 mm | 57.462 ± 0.174 mm |
| hub | 35 mm | 34.842 ± 0.086 mm |
| bore | 10 mm | 9.950 ± 0.055 mm |
| height of the hub above the gear's face | 10 mm | 9.931 ± 0.084 mm |
| height of the gear's face above the turntable | 10 mm | 10.108 ± 0.137 mm |
| total height above the turntable | 20 mm | 20.039 ± 0.124 mm |

- **The hub agrees with section 8 to 0.002 mm.** The fitted model lies 0.044 mm (0.7 px) beside the photos' edges. Most of
  that is real: the gear's teeth taper, and those of its CAD model do not.
- On made-up photos of a part that differs from its CAD model by up to 0.15 mm, all sizes are found to 0.004 mm, from a
  start that is 0.4 mm and 0.9° off (`tests/test_edges.cpp`).
- One size of the CAD model is missing: too few edges show the 3.24 mm screw hole in the hub.
- Refused for the rod and the bar: only 15 % and 10 % of their outlines show a clear edge, because metal mirrors its
  background. At least half is required.

**10. The side no camera sees** (`tools/full_length.py`). Heights start at the turntable beside the part, because the side
it stands on is hidden. How good is that? The two scans of the bar show one end each, and the texture on its sides joins
them: the full length is **49.871 mm**, and the four sides agree to 0.005 mm (standard deviation). The heights measured from
the turntable are 0.05 mm shorter in both scans: its surface is not perfectly flat. That is the uncertainty used for it.

**11. Against precise 3D scans** (`apps/dense_dtu.cpp`, `tools/compare_dtu.py`). How good is the stereo of section 4 on objects
whose true shape is known? The DTU benchmark has photos with known cameras and structured-light scans. Two of its objects are
reconstructed with the same code, and the benchmark's own rules compare the result with the scans, without lining it up first.

![Our reconstructions, coloured by their distance to the 3D scan](docs/dtu.png)

*Our reconstructions. Grey: on the scan. Orange: 1 mm or more beside it.*

| mean error in mm: accuracy / completeness / both | flower pot | model house |
|---|---|---|
| OpenMVS 2.4, on the same photos | 0.249 / 0.277 / **0.263** | 0.283 / 0.304 / **0.294** |
| **this project** | 0.286 / 0.333 / **0.309** | 0.336 / 0.402 / **0.369** |
| Tola et al., published result | 0.223 / 0.453 / 0.338 | 0.267 / 0.614 / 0.440 |
| Furukawa and Ponce, published result | 0.345 / 0.407 / 0.376 | 0.389 / 0.515 / 0.452 |

- Accuracy is the distance from the reconstruction to the scan, completeness the distance from the scan to the reconstruction.
- Half of our points are within 0.22 and 0.23 mm of the scan, about one pixel. OpenMVS finds more of the surface (90 to 91 %
  within 0.5 mm, ours 80 to 85 %). Nothing was tuned on these two objects.
- These are errors of single points. The sizes above are fitted to thousands of points, from photos with finer pixels.

Why it is done this way: [docs/decisions.md](docs/decisions.md).

## Run it

On macOS. The commands take about 40 minutes on an Apple M4 Pro, the optional ones 20 more, and download 7.3 GB.

```bash
brew install cmake ceres-solver nlohmann-json opencv nanoflann tbb googletest uv
```
```bash
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -r requirements.txt
```
```bash
cmake -S . -B build && cmake --build build -j && build/tests
```
```bash
python3 tools/download.py atb1_bar-16mm/pose-a atb1_gear-large/pose-a
```
```bash
.venv/bin/python tools/table_map.py atb1_bar-16mm/pose-a && .venv/bin/python tools/table_map.py atb1_gear-large/pose-a
```
```bash
build/calibrate data/out/atb1_bar-16mm/pose-a
```
```bash
.venv/bin/python tools/part_points.py atb1_bar-16mm/pose-a 14 54 && build/calibrate data/out/atb1_bar-16mm/pose-a
```
```bash
build/calibrate data/out/atb1_gear-large/pose-a data/out/atb1_bar-16mm/pose-a/rig.json
```
```bash
build/dense data/out/atb1_bar-16mm/pose-a data/moad/atb1_bar-16mm/pose-a/DSLR 14 54 && .venv/bin/python tools/mesh.py atb1_bar-16mm/pose-a
```
```bash
build/dense data/out/atb1_gear-large/pose-a data/moad/atb1_gear-large/pose-a/DSLR 34 24 && .venv/bin/python tools/mesh.py atb1_gear-large/pose-a
```
```bash
.venv/bin/python tools/deviation.py atb1_bar-16mm/pose-a && .venv/bin/python tools/deviation.py atb1_gear-large/pose-a
```
```bash
build/measure data/out/atb1_bar-16mm/pose-a data/moad/atb1_bar-16mm/cad/bar-16mm_cad.stl data/moad/atb1_bar-16mm/pose-a/DSLR
```
```bash
build/measure data/out/atb1_gear-large/pose-a data/moad/atb1_gear-large/cad/gear-large_cad.stl data/moad/atb1_gear-large/pose-a/DSLR
```
```bash
python3 tools/download.py atb1_bar-16mm/pose-b && .venv/bin/python tools/table_map.py atb1_bar-16mm/pose-b
```
```bash
build/calibrate data/out/atb1_bar-16mm/pose-b && .venv/bin/python tools/part_points.py atb1_bar-16mm/pose-b 14 54 && build/calibrate data/out/atb1_bar-16mm/pose-b
```
```bash
.venv/bin/python tools/repeat.py atb1_bar-16mm 14 54 pose-a pose-b
```
```bash
build/dense data/out/atb1_bar-16mm/pose-b data/moad/atb1_bar-16mm/pose-b/DSLR 14 54 && .venv/bin/python tools/full_length.py atb1_bar-16mm pose-a pose-b
```
```bash
python3 tools/download.py atb1_rod-16mm/pose-a && .venv/bin/python tools/table_map.py atb1_rod-16mm/pose-a
```
```bash
build/calibrate data/out/atb1_rod-16mm/pose-a data/out/atb1_bar-16mm/pose-a/rig.json
```
```bash
build/dense data/out/atb1_rod-16mm/pose-a data/moad/atb1_rod-16mm/pose-a/DSLR 14 54
```
```bash
build/measure data/out/atb1_rod-16mm/pose-a data/moad/atb1_rod-16mm/cad/rod-16mm_cad.stl data/moad/atb1_rod-16mm/pose-a/DSLR
```
```bash
python3 tools/download_dtu.py && mkdir -p data/out/dtu
```
```bash
build/dense_dtu data/dtu 1 data/out/dtu/own_1.ply && build/dense_dtu data/dtu 6 data/out/dtu/own_6.ply
```
```bash
.venv/bin/python tools/compare_dtu.py
```
```bash
.venv/bin/python -m pytest -s tests
```

Optional, after unpacking an [OpenMVS release](https://github.com/cdcseacave/openMVS/releases) to `../openmvs`:

```bash
.venv/bin/python tools/openmvs.py atb1_bar-16mm/pose-a 14 54 ../openmvs && .venv/bin/python tools/deviation.py atb1_bar-16mm/pose-a
```
```bash
.venv/bin/python tools/openmvs.py atb1_gear-large/pose-a 34 24 ../openmvs && .venv/bin/python tools/deviation.py atb1_gear-large/pose-a
```
```bash
.venv/bin/python tools/openmvs_dtu.py ../openmvs
```

## Limits

- **No independent reference for the real parts.** Their sizes are compared with CAD models, and real parts differ from those.
  What supports the numbers: repeated scans, independent methods that agree, made-up parts, and the comparison with 3D scans.
- **The scale** rests on the turntable's checkerboard, taken as 1-inch squares. If they are not, all sizes change alike.
- **Stereo needs texture.** Smooth or shiny faces are left open, or measured from edges.
- **Edges need contrast:** a bright part before something dark, or the other way round. Metal seen at a flat angle mirrors its
  background, so flat metal faces cannot be measured this way.
- **For free shapes, OpenMVS is the better choice** (section 11). The own stereo keeps sharper edges on machined parts (section 5).
