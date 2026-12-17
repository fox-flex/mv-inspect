# Run everything

All commands, in order. They take about 40 minutes on an Apple M4 Pro (macOS), the optional ones 20 more, and download 7.3 GB. Results are
written to `data/out`, photos to `data/moad` and `data/dtu`.

## Setup

```bash
brew install cmake ceres-solver nlohmann-json opencv nanoflann tbb googletest uv
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -r requirements.txt
cmake -S . -B build && cmake --build build -j
```

Tests (about a minute):

```bash
build/tests
.venv/bin/python -m pytest -s tests
```

## Steel bar

The two numbers after a scan are the part's radius and height in mm, seen from the turntable's centre.

```bash
python3 tools/download.py atb1_bar-16mm/pose-a
.venv/bin/python tools/table_map.py atb1_bar-16mm/pose-a
build/calibrate data/out/atb1_bar-16mm/pose-a
.venv/bin/python tools/part_points.py atb1_bar-16mm/pose-a 14 54
build/calibrate data/out/atb1_bar-16mm/pose-a
build/dense data/out/atb1_bar-16mm/pose-a data/moad/atb1_bar-16mm/pose-a/DSLR 14 54
.venv/bin/python tools/mesh.py atb1_bar-16mm/pose-a
.venv/bin/python tools/deviation.py atb1_bar-16mm/pose-a
build/measure data/out/atb1_bar-16mm/pose-a data/moad/atb1_bar-16mm/cad/bar-16mm_cad.stl data/moad/atb1_bar-16mm/pose-a/DSLR
```

## Gear

It has no texture, so the top camera's lens comes from the bar's scan.

```bash
python3 tools/download.py atb1_gear-large/pose-a
.venv/bin/python tools/table_map.py atb1_gear-large/pose-a
build/calibrate data/out/atb1_gear-large/pose-a data/out/atb1_bar-16mm/pose-a/rig.json
build/dense data/out/atb1_gear-large/pose-a data/moad/atb1_gear-large/pose-a/DSLR 34 24
.venv/bin/python tools/mesh.py atb1_gear-large/pose-a
.venv/bin/python tools/deviation.py atb1_gear-large/pose-a
build/measure data/out/atb1_gear-large/pose-a data/moad/atb1_gear-large/cad/gear-large_cad.stl data/moad/atb1_gear-large/pose-a/DSLR
```

## Shiny rod

```bash
python3 tools/download.py atb1_rod-16mm/pose-a
.venv/bin/python tools/table_map.py atb1_rod-16mm/pose-a
build/calibrate data/out/atb1_rod-16mm/pose-a data/out/atb1_bar-16mm/pose-a/rig.json
build/dense data/out/atb1_rod-16mm/pose-a data/moad/atb1_rod-16mm/pose-a/DSLR 14 54
build/measure data/out/atb1_rod-16mm/pose-a data/moad/atb1_rod-16mm/cad/rod-16mm_cad.stl data/moad/atb1_rod-16mm/pose-a/DSLR
```

## Second scan of the bar: repeatability and full length

```bash
python3 tools/download.py atb1_bar-16mm/pose-b
.venv/bin/python tools/table_map.py atb1_bar-16mm/pose-b
build/calibrate data/out/atb1_bar-16mm/pose-b
.venv/bin/python tools/part_points.py atb1_bar-16mm/pose-b 14 54
build/calibrate data/out/atb1_bar-16mm/pose-b
.venv/bin/python tools/repeat.py atb1_bar-16mm 14 54 pose-a pose-b
build/dense data/out/atb1_bar-16mm/pose-b data/moad/atb1_bar-16mm/pose-b/DSLR 14 54
.venv/bin/python tools/full_length.py atb1_bar-16mm pose-a pose-b
```

## DTU benchmark

Fetches only the 542 MB that are needed out of a 6.9 GB file. The two reconstructions take about 9 minutes each.

```bash
python3 tools/download_dtu.py
mkdir -p data/out/dtu
build/dense_dtu data/dtu 1 data/out/dtu/own_1.ply
build/dense_dtu data/dtu 6 data/out/dtu/own_6.ply
.venv/bin/python tools/compare_dtu.py
```

## Optional: OpenMVS

Unpack an [OpenMVS release](https://github.com/cdcseacave/openMVS/releases) to `../openmvs` first. The comparisons then include it.

```bash
.venv/bin/python tools/openmvs.py atb1_bar-16mm/pose-a 14 54 ../openmvs
.venv/bin/python tools/deviation.py atb1_bar-16mm/pose-a
.venv/bin/python tools/openmvs.py atb1_gear-large/pose-a 34 24 ../openmvs
.venv/bin/python tools/deviation.py atb1_gear-large/pose-a
.venv/bin/python tools/openmvs_dtu.py ../openmvs
.venv/bin/python tools/compare_dtu.py
```
