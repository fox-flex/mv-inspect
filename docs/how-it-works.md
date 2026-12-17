# How it works

Every step with its result and how it was checked. All numbers come from one run of the commands in
[reproduce.md](reproduce.md). The reasons behind the choices are in [decisions.md](decisions.md) (D1 to D14).

1. [Turntable map](#1-turntable-map): where is each photo?
2. [Bundle adjustment](#2-bundle-adjustment): lenses, cameras and turntable in one solve
3. [Real scans and scale](#3-real-scans-and-scale)
4. [Dense surface](#4-dense-surface): multi-view stereo, with OpenMVS as a second opinion
5. [Deviation from CAD](#5-deviation-from-cad)
6. [Dimensions with uncertainty](#6-dimensions-with-uncertainty)
7. [Repeatability](#7-repeatability): does the stated uncertainty hold?
8. [Shiny and plain parts](#8-shiny-and-plain-parts): measuring from outlines
9. [The CAD model in the photos](#9-the-cad-model-in-the-photos): registration by edges
10. [The side no camera sees](#10-the-side-no-camera-sees)
11. [Comparison with 3D scans](#11-comparison-with-3d-scans)

## The data

The parts come from [MOADv2](https://github.com/pgavriel/MOADv2). Each scan is 360 photos of 24 megapixels, from 5 fixed cameras at
72 turntable steps, and every part has a CAD model.

| Part | Why it was picked |
|---|---|
| steel bar, 16 x 10 x 50 mm, two scans | flat faces and visible texture |
| white plastic gear, Ø 62 mm | almost no texture |
| steel rod, Ø 16 mm | shiny, with reflections that move |

MOADv2 also ships a camera position for every photo, but those are computed, not measured: its 161 scans share five camera files,
with perfect circles and steps of exactly 5°. Here they are only the starting point.

## 1. Turntable map

[`tools/table_map.py`](../tools/table_map.py) · decisions D1, D2

The turntable is visible in every photo and turns together with the part, so it is what locates the cameras. All photos are
combined into one top-down map of it. The map's points (checkerboard corners, scratches, dust) are then found again in every photo.

- All 360 photos are located, for the plain gear as well as for the steel bar. The lowest camera has about 150 points per photo,
  the others 574 to 754 (medians).
- On rendered photos, where the true positions are known, the median error is 0.08 to 0.13 px.

## 2. Bundle adjustment

[`src/bundle.cpp`](../src/bundle.cpp) · decisions D3, D4

Finds the lenses, camera positions, turntable motion and 3D points that together explain all found points best: 5 cameras,
72 turntable steps and a small image shift per photo, solved with Ceres.

- Tested on a made-up rig with the flaws of a real one: imperfect lenses, shaking cameras, wrong matches. At the part, the start is
  76 to 164 px off, depending on the camera. After the solve it is 0.11 px or less in 95 % of the photos.
- The turntable alone is enough for four of the five cameras. The one that looks straight down also needs some points above the
  turntable, for example texture on a part.
- 158,000 observations take about 3 seconds on an Apple M4 Pro.

## 3. Real scans and scale

[`apps/calibrate.cpp`](../apps/calibrate.cpp), [`tools/part_points.py`](../tools/part_points.py) · decisions D4, D5

The scale comes from the turntable's checkerboard, whose squares are taken as 1 inch. The texture on the steel bar is followed through
the photos. That completes the calibration of the top camera and gives independent checks.

| | Steel bar | Gear |
|---|---|---|
| typical error with the shipped positions, cameras 1 to 5 | 41, 43, 57, 53, 68 px | 42, 42, 58, 51, 70 px |
| typical error after the solve | 0.61, 0.25, 0.23, 0.15, 0.20 px | 0.59, 0.23, 0.23, 0.14, 0.21 px |
| scale check: cross-section of the bar (CAD: 16 x 10 mm) | **16.01 x 10.02 mm** | |
| camera check: height of the same point from two cameras alone | within 0.43 % | no texture |

## 4. Dense surface

[`src/stereo.cpp`](../src/stereo.cpp), [`apps/dense.cpp`](../apps/dense.cpp), [`tools/mesh.py`](../tools/mesh.py) · decisions D6, D7

PatchMatch stereo, written for this project. Every pixel of 120 photos gets a depth and a surface direction by comparing it with eight
photos from other directions. Depths that at least three other photos confirm are joined into a cloud, and Poisson reconstruction turns
the cloud into a mesh.

- On made-up photos with known depths, 99 % of a block's pixels get a depth, with a median error of 0.014 mm. The joined cloud is
  within 0.003 mm (median) and 0.08 mm (95 %) of the true surface.
- The steel bar is complete except for its underside. Of the gear, only teeth, rims and bore are found: its smooth white faces have
  nothing to match, and they are left open instead of being filled with a guess.

**OpenMVS as a second opinion** ([`tools/openmvs.py`](../tools/openmvs.py)). [OpenMVS](https://github.com/cdcseacave/openMVS), an established
open-source program, gets the same 120 photos and camera positions.

| | This project | OpenMVS 2.4 |
|---|---|---|
| steel bar | 1 min, 2,697 mm² of surface | 5 min, 2,576 mm² |
| gear | 2 min, 3,385 mm², smooth faces left open | 5 min, 5,842 mm², smooth faces closed |

Both find the same shape of the bar. OpenMVS gives a smoother mesh, this project keeps the edges sharper. On the gear, OpenMVS closes
the faces without texture, but that surface is a guess and not a measurement.

## 5. Deviation from CAD

[`src/align.cpp`](../src/align.cpp), [`tools/deviation.py`](../tools/deviation.py) · decision D8

Each mesh is lined up with the CAD model by ICP and compared with it in both directions: how far is the mesh from the CAD surface, and
how much of the CAD surface does it cover?

![Deviation from the CAD model](deviation.png)

| Distance to the CAD surface: median / 90 % (share covered within 0.2 mm) | Steel bar | Gear |
|---|---|---|
| this project | **0.021 / 0.116 mm (94 %)** | 0.215 / 0.631 mm (19 %) |
| OpenMVS | 0.050 / 0.186 mm (88 %) | 0.364 / 1.185 mm (24 %) |
| detailed mesh that comes with MOADv2, made for simulation | 0.443 / 1.347 mm (28 %) | 0.432 / 2.704 mm (19 %) |

- **The bar itself differs from its CAD model.** Its top slopes by about 1.1°, and two of its long edges are bevelled. This project and
  OpenMVS both find this, independently of each other.
- **The gear shows the limit of dense stereo.** Its teeth are as wide as the 1.6 mm patches that are compared. The gaps between them fit
  the CAD model, but the tips come out over a millimetre too low. Sections 8 and 9 solve this in another way.

## 6. Dimensions with uncertainty

[`src/features.cpp`](../src/features.cpp), [`apps/measure.cpp`](../apps/measure.cpp) · decision D9

The CAD model says which faces there are. Each face is fitted to the measured points that belong to it, and distances and diameters
follow from the fits.

| Steel bar | CAD | Measured (± two standard deviations) | Difference |
|---|---|---|---|
| width | 16 mm | **16.020 ± 0.033 mm** | +0.020 mm |
| thickness | 10 mm | **9.983 ± 0.021 mm** | -0.017 mm |
| height, from the turntable to the middle of the top | 50 mm | **49.821 ± 0.142 mm** | -0.179 mm, more than the uncertainty |

- The uncertainty has four sources: the surface points, the solved cameras, the scale (0.1 % of the length) and, for heights, the turntable
  under the part (section 10). The last two dominate.
- On a made-up part with known sizes, 94 % of 240 errors are within the stated uncertainty. 95 % would be ideal.
- If less than half of a face was measured, the program refuses to give a number. That is the case for all faces of the gear.

## 7. Repeatability

[`tools/repeat.py`](../tools/repeat.py) · decision D10

Does the stated uncertainty hold? In the second scan of the bar it stands upside down. Both scans are split into three groups that share no
photo, and for each group everything is solved and measured again, starting with the cameras.

| Steel bar, six measurements | Height | Width | Thickness |
|---|---|---|---|
| mean | 49.826 mm | 16.019 mm | 9.984 mm |
| standard deviation | **0.007 mm** | **0.002 mm** | **0.003 mm** |
| stated, from surface and cameras | 0.009 mm | 0.004 mm | 0.004 mm |

- The results scatter 0.6 to 0.8 times as much as stated, so the uncertainty is not too optimistic.
- Errors of the scale and the turntable do not show up here, because every scan uses the same ones.
- **Both ends of the bar are cut about 1° off square.** The upper end is measured directly, the lower one shows as a lean of the whole bar.
  The second scan swaps the ends and finds the same: 0.8° and 1.1° in the first scan, 1.0° and 1.1° in the second.

## 8. Shiny and plain parts

[`src/outline.cpp`](../src/outline.cpp) · decision D11

Stereo needs texture that turns with the part. The rod has reflections that stay in place while it turns, and the gear has no texture at all.
But both have an outline, and a line of sight that just passes the outline touches the surface. So all outlines together give thousands of
surface points around the part, without any texture.

| Diameter | CAD | From the surface (stereo) | From the outlines |
|---|---|---|---|
| steel rod | 16 mm | **15.891 ± 0.037 mm** | **15.895 ± 0.060 mm** |
| gear, hub | 35 mm | not enough points | **34.840 ± 0.086 mm** |
| gear, across the teeth | 62 mm | not enough points | **61.759 ± 0.134 mm** |

- **Two independent methods agree on the rod to 0.004 mm.** It is 0.11 mm thinner than its CAD model, which is just within the usual tolerance
  for drawn steel (h11). 16 % of its stereo points are false and lie inside the metal, but the fit leaves them out.
- **Where exactly is an edge?** Cameras do not store light linearly, so bright things look larger than they are. The correction is found on the
  turntable's checkerboard. On a made-up cylinder of 35 mm it takes the error from 0.07 mm to 0.003 mm.

## 9. The CAD model in the photos

[`src/edges.cpp`](../src/edges.cpp) · decision D12

Registers the CAD model directly to the photos. For every photo the program works out which edges of the model form its outline and finds
them in the photo. Then it solves for the position of the part and for how far each of its faces is from where the CAD model has it. So one
fit gives all sizes.

| Gear | CAD | Measured |
|---|---|---|
| across the teeth | 62 mm | 61.698 ± 0.156 mm |
| between the teeth | 57.51 mm | 57.462 ± 0.174 mm |
| hub | 35 mm | 34.842 ± 0.086 mm |
| bore | 10 mm | 9.950 ± 0.055 mm |
| height of the hub above the gear's face | 10 mm | 9.931 ± 0.084 mm |
| height of the gear's face above the turntable | 10 mm | 10.108 ± 0.137 mm |
| total height above the turntable | 20 mm | 20.039 ± 0.124 mm |

- **The hub agrees with section 8 to 0.002 mm.** The fitted model lies 0.044 mm (0.7 px) beside the photos' edges. Most of that is real: the
  gear's teeth taper, and those of its CAD model do not.
- On made-up photos of a part that differs from its CAD model by up to 0.15 mm, all sizes are found to 0.004 mm, from a start that is 0.4 mm
  and 0.9° off.
- One size is missing: too few edges show the 3.24 mm screw hole in the hub.
- Refused for the rod and the bar: only 15 % and 10 % of their outlines show a clear edge, because metal mirrors its background. At least half
  is required.

## 10. The side no camera sees

[`tools/full_length.py`](../tools/full_length.py) · decision D13

Heights start at the turntable beside the part, because the side it stands on is hidden. How good is that? The two scans of the bar show one
end each, and the texture on its sides joins them. The full length is **49.871 mm**, and the four sides agree to 0.005 mm (standard deviation).

The heights measured from the turntable are 0.05 mm shorter in both scans, because its surface is not perfectly flat. That is the uncertainty
used for it.

## 11. Comparison with 3D scans

[`apps/dense_dtu.cpp`](../apps/dense_dtu.cpp), [`tools/compare_dtu.py`](../tools/compare_dtu.py) · decision D14

How good is the stereo of section 4 on objects whose true shape is known? The DTU benchmark (Jensen et al., CVPR 2014) has photos with known
cameras and precise structured-light scans. Two of its objects are reconstructed with the same code, and the benchmark's own rules compare the
result with the scans, without lining it up first.

![Our reconstructions, coloured by their distance to the 3D scan](dtu.png)

*Grey: on the scan. Orange: 1 mm or more beside it.*

| Mean error in mm: accuracy / completeness / both | Flower pot | Model house |
|---|---|---|
| OpenMVS 2.4, on the same photos | 0.249 / 0.277 / **0.263** | 0.283 / 0.304 / **0.294** |
| **this project** | 0.286 / 0.333 / **0.309** | 0.336 / 0.402 / **0.369** |
| Tola et al., published result | 0.223 / 0.453 / 0.338 | 0.267 / 0.614 / 0.440 |
| Furukawa and Ponce, published result | 0.345 / 0.407 / 0.376 | 0.389 / 0.515 / 0.452 |

- Accuracy is the distance from the reconstruction to the scan, completeness the distance from the scan to the reconstruction.
- Half of the points are within 0.22 and 0.23 mm of the scan, about one pixel. OpenMVS finds more of the surface: 90 to 91 % within 0.5 mm,
  against 80 to 85 % here. Nothing was tuned on these two objects.
- These are errors of single points. The sizes in the sections above are fitted to thousands of points, from photos with finer pixels.
