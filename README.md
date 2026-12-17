# mv-inspect

**Measures industrial parts from photos: from 360 images to dimensions in millimetres, each with its uncertainty.**

![C++ 20](https://img.shields.io/badge/C%2B%2B-20-blue) ![Python 3.12](https://img.shields.io/badge/Python-3.12-blue) ![Licence: MIT](https://img.shields.io/badge/licence-MIT-green)

A part stands on a turntable and is photographed from all sides. mv-inspect works out where every camera was, rebuilds the
part as a 3D mesh, compares it with its CAD model, and measures it.

![From photos to dimensions in four steps](docs/overview.png)

<sub>Real results for a steel bar of 16 x 10 x 50 mm.</sub>

## Results

| Part | Measured | How it was checked |
|---|---|---|
| Steel bar, 16 x 10 mm | **16.020 ± 0.033 mm** and **9.983 ± 0.021 mm** | six measurements from separate photos agree to 0.003 mm (standard deviation) |
| Shiny steel rod, Ø 16 mm | **Ø 15.891 ± 0.037 mm** | a second, independent method gives 15.895 mm |
| White plastic gear without texture | seven sizes, for example the hub: **Ø 34.842 ± 0.086 mm** (CAD: 35 mm) | the same method finds known sizes in made-up photos to 0.004 mm |
| Two objects of the DTU benchmark | mean error **0.31 mm** and **0.37 mm** | precise 3D scans; ahead of two published methods, behind OpenMVS |

± is two standard deviations.

![Two reconstructed objects of the DTU benchmark](docs/dtu.png)

<sub>Both DTU objects, rebuilt from 49 photos each. Grey: on the 3D scan. Orange: 1 mm or more beside it.</sub>

## How it works

1. **Find the cameras.** The checkerboard, scratches and dust on the turntable locate every photo. Bundle adjustment then solves
   all lenses, camera positions and turntable steps together.
2. **Rebuild the surface.** PatchMatch multi-view stereo, written in C++ for this project, gives a dense point cloud, and Poisson
   reconstruction turns it into a mesh.
3. **Compare with CAD.** ICP lines the mesh up with the CAD model and shows where the part differs from it.
4. **Measure.** Planes and cylinders are fitted to the surface. The ± covers the surface, the cameras, the scale and the turntable.
5. **Difficult parts.** Shiny metal and plain plastic have no usable texture. Their edges are found in the photos instead, by
   fitting the CAD model to them (CAD-to-image registration).

## Documentation

| | |
|---|---|
| [How it works](docs/how-it-works.md) | every step in detail, with its results and checks |
| [Run everything](docs/reproduce.md) | all commands for all parts, in order |
| [Design decisions](docs/decisions.md) | why it is built this way, and what was tried and rejected |

## Try it

On macOS with [Homebrew](https://brew.sh). The steel bar takes about 5 minutes, after a download of 1.7 GB.

```bash
brew install cmake ceres-solver nlohmann-json opencv nanoflann tbb googletest uv
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -r requirements.txt
cmake -S . -B build && cmake --build build -j

python3 tools/download.py atb1_bar-16mm/pose-a

# 1. Cameras: find the turntable's marks, solve, add the texture on the part, solve again
.venv/bin/python tools/table_map.py atb1_bar-16mm/pose-a
build/calibrate data/out/atb1_bar-16mm/pose-a
.venv/bin/python tools/part_points.py atb1_bar-16mm/pose-a 14 54
build/calibrate data/out/atb1_bar-16mm/pose-a

# 2. Surface: the part lies within 14 mm of the centre and is 54 mm high at most
build/dense data/out/atb1_bar-16mm/pose-a data/moad/atb1_bar-16mm/pose-a/DSLR 14 54

# 3. and 4. Line it up with the CAD model and measure
build/measure data/out/atb1_bar-16mm/pose-a data/moad/atb1_bar-16mm/cad/bar-16mm_cad.stl data/moad/atb1_bar-16mm/pose-a/DSLR
```

The last command prints (shortened):

```
dimension          CAD     measured            difference
distance         50.00     49.821 +- 0.142 mm    -0.179 *
distance         16.00     16.020 +- 0.033 mm    +0.020
distance         10.00      9.983 +- 0.021 mm    -0.017
+- is two standard deviations. * marks differences larger than that.
```

## Project structure

| Folder | Contents |
|---|---|
| `src/` | C++ library: bundle adjustment, stereo, CAD alignment, measuring, edges |
| `apps/` | C++ programs built on it: `calibrate`, `dense`, `align`, `measure`, `dense_dtu` |
| `tools/` | Python: downloads, turntable map, meshing, comparisons |
| `tests/` | 30 tests, most of them on made-up data whose answers are known exactly |

Built with Ceres, Eigen, OpenCV, nanoflann, TBB and Open3D. The ICP comes from [surface-align](https://github.com/fox-flex/surface-align).

## Limits

- **Scale:** it rests on the turntable's checkerboard, taken as 1-inch squares. An error there would change all sizes alike.
- **No independent reference:** nobody measured the real parts with a precise instrument. The checks above support the numbers.
- **Texture or contrast is needed:** a surface needs one of them to be measured. Flat, shiny metal faces have neither.
- **Free shapes:** OpenMVS reconstructs them better. The stereo of this project keeps sharper edges on machined parts.

## Data and licence

The code is under the [MIT licence](LICENSE). The photos are not part of this repository and have their own terms:

- [MOADv2](https://github.com/pgavriel/MOADv2) (NIST and UMass Lowell): photos and CAD models of the parts. No licence is stated.
- [DTU](https://roboimagedata.compute.dtu.dk/?page_id=36): benchmark with 3D scans. Free to use with citation: R. Jensen, A. Dahl,
  G. Vogiatzis, E. Tola, H. Aanæs, *Large Scale Multi-view Stereopsis Evaluation*, CVPR 2014.
