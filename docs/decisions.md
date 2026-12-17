# Design decisions

Short records of the choices that shaped the code, and why. What the code does is described in [how-it-works.md](how-it-works.md).

## D1. Locate the cameras from the turntable, not from the part

**Question.** Which points in the photos should the camera poses come from?

The usual way (as in COLMAP) is to match features on everything that is visible. That ties the poses to
the part: a white plastic gear has almost no features, and on shiny metal they are highlights that move
with the light. The turntable is visible in every photo, turns together with the part, and is covered with
usable marks: a checkerboard ring, scratches and dust.

**Decision.** Use only the turntable. The poses are then equally good for any part, and problems with the
part's surface can only show up later, in the dense reconstruction, where they belong.

**Check.** The steel bar and the textureless gear behave the same: all 360 photos are located in both
scans, and the median number of points per photo differs by less than 5 % for every camera.

## D2. One map for all photos, not photo-to-photo matching

Every photo is matched to the same top-down map of the turntable. Errors therefore cannot add up from one
turntable step to the next, and there is no loop to close after a full turn.

The table is nearly flat, so a homography predicts how each patch of the map looks from any camera. That
is why plain normalised correlation is enough even for camera 1, which looks along the table at only 10°.

- **Nearly flat is not flat.** Seen from camera 1, some points miss the homography by several pixels. Here
  it only predicts where to look and removes outliers, with a tolerance per camera. The height of each
  point is solved in the bundle adjustment.
- **A patch must be fixed in both directions.** A patch that contains only a straight checkerboard edge
  scores high anywhere along that edge. Such patches are skipped, judged as the photo sees them: at a low
  angle, a corner that is on the map patch can be outside the photo patch.
- **Accuracy is tested on rendered photos** with known point positions. The first version was off by
  0.41 px (median) because it dropped the fraction of a pixel of the predicted position. The real photos
  alone would have passed that off as noise.

## D3. Solve one rig, not 360 separate cameras

The 360 photos come from 5 fixed cameras and 72 turntable positions. The bundle adjustment solves exactly
that: 5 lenses, 5 camera poses and 72 turntable motions, together with the points. Each turntable position is
then confirmed by five cameras, and each camera by 72 positions, instead of every photo standing alone.

**The cameras are not perfectly still.** On the real photos, the largest error left by this model was a
common shift of the whole image, different in every photo, of about 0.2 px. A shift per photo is therefore
part of the model. It halved the remaining error of cameras 4 and 5, from about 0.3 to 0.15 px.

**Solver.** Ceres with automatic derivatives. The points are eliminated first (Schur complement), so about
1200 unknowns remain and a dense factorisation is fast enough. A first pass with a robust loss finds the
outliers, a second pass without them gives the result.

## D4. What a flat turntable cannot tell

A flat target leaves some values weakly determined, and it depends on the camera's angle which ones.

- **Cameras 1 to 4** look at the turntable at an angle. It is enough for them, even for points high above it.
- **Camera 5** looks straight down. A longer focal length then looks the same as a larger distance, and a
  slightly off-centre lens looks the same as a slight tilt. Neither matters on the turntable, but both do above
  it: on the made-up rig in `tests/test_bundle.cpp`, camera 5 is off by 1.1 px at the part, the others by 0.1 px.

**Decision.** Camera 5 takes its focal length from the other four, which are the same lens model at the same
zoom stop. Its tilt comes from points above the turntable: the solver accepts free points, for example texture
on a part. With them, camera 5 is as good as the others (0.08 px). A part without texture takes camera 5's lens
from the scan of a textured one.

**On the real scans.** The steel bar has thousands of such points. A fifth of them are kept out of the solve and
located twice, from one camera alone and from the next one alone: the heights agree to 0.43 % or better for all
cameras, 0.2 mm at the top of the bar. The gear has no texture. With and without the bar's lens, camera 5 sees
the gear's top 1.2 px (0.08 mm) apart, while the other cameras move by less than 0.1 px.

**Rejected.** Modelling the off-centre lens (tangential distortion). It fitted the turntable slightly better,
but moved camera 1's image centre by 800 px, and it did not improve anything at the height of the part.

## D5. Scale from the checkerboard, checked on the steel bar

Photos alone have no scale, so one length must be known. The checkerboard on the turntable is in every scan, and
its corners fit a regular grid to 0.10 mm (standard deviation per axis).

- **The size of its squares is an assumption.** MOADv2 does not document the print. One inch (25.4 mm) is the
  obvious size for a 24-inch turntable, and the steel bar confirms it: with this scale the bar measures
  16.01 x 10.02 mm, and its CAD model says 16 x 10 mm.
- **The print is not perfect.** It is 0.1 % too long in one direction and as much too short in the other, the
  same in both scans. The grid fit allows for that and takes the mean. So the scale is good to about 0.1 %, which
  is 0.06 mm on the largest dimension here, the 62 mm gear.

**Rejected.** Taking the scale from the bar. It would only exist in one scan, and there would be nothing left to
check it with.

## D6. Own dense stereo instead of a library

COLMAP's dense stage needs an NVIDIA GPU, and OpenMVS is AGPL. With the poses solved and the part inside a small
known volume, the core of PatchMatch stereo is short enough to write and to understand completely:

1. Every pixel holds a small plane (depth and direction), at first a random one.
2. The plane is scored by comparing a 13 x 13 pixel patch with the same piece of surface in eight other photos
   (normalised correlation, average of the best three, because some photos are blocked or show glare).
3. Pixels try their neighbours' planes and small random changes, and keep what scores better. Good planes spread
   within a few passes.

**What is accepted.** Most of the quality comes from throwing results away:

- A depth needs three other photos whose own depth agrees within 0.2 mm.
- A point is dropped if other photos look through it and see something behind. Stereo makes such points at edges,
  where a patch covers both the part and its background. Asking only the neighbouring photos did not help, because
  they make the same mistake; asking all 120 did. Only confirmed depths may vote: with the raw ones, correct surface
  was dropped as well.

**Limit.** No texture, no depth. On the gear only the teeth, rims and bore are found. The mesh stays open there: an
invented surface would look better and measure worse.

## D7. OpenMVS as an alternative and a check

`tools/openmvs.py` gives OpenMVS the same photos, camera poses and resolution as `build/dense`. The two share no
stereo code, so where they agree, the result does not depend on a mistake in ours.

- **What it needs to work here.** All solved points lie on the turntable. OpenMVS takes them for the whole scene
  and, by default, cuts away everything more than a millimetre above it, which is the part. Its region of interest
  has to be switched off. All other settings are the defaults.
- **The hand-over is tested** (`tests/test_openmvs.py`): a dot drawn into a made-up photo is found where the exported
  camera says it is, to 0.05 px. OpenMVS reads COLMAP files, which count pixels from their corner, while this project
  counts from their centre.
- **Which one is used.** The next steps use our mesh. It keeps the edges, is faster, needs no extra program, and does
  not close gaps with a guess. OpenMVS remains as a second opinion.
- **Licence.** OpenMVS is AGPL. It is started as a separate program, and nothing of it is part of this repository.

## D8. Lining up mesh and CAD model

- **Finding the start by trying.** The part stands on the turntable, so there are only six sides it can stand on, times
  the turn around the vertical axis. All 216 combinations of side and 10 degree steps are tried with a short ICP, and
  the best is refined. That takes about three seconds and needs no features. Feature-based global registration was the
  weak spot of surface-align on small, symmetric parts, which is what we have here.
- **ICP from surface-align.** Robust point-to-plane ICP with Tukey weights. It is tuned for metres and 0.3 mm of sensor
  noise. Our noise is ten times lower, so everything is passed to it ten times larger.
- **Symmetry.** The bar looks the same after half a turn, the gear after 6 degrees. Any of these positions is right.
- **Two numbers, not one.** Accuracy (mesh to CAD) alone would reward leaving out everything difficult, completeness
  (CAD to mesh) alone would reward guessing. The gear shows why both are needed: OpenMVS closes its faces, yet covers
  hardly more of the CAD surface correctly than the open mesh does.

## D9. Dimensions and their uncertainty

**Guided by the CAD model.** Its planes and cylinders are found first. A measured point counts for a face if it is
within 0.5 mm of it, looks the same way, and is at least 0.8 mm away from any other face, because stereo rounds off
edges. Points far from the bulk are left out: reflections look like points behind the surface and would pull it inwards.

**When to refuse.** A face needs measured points on at least half of its area. Without this rule the gear's hub came out
as 34.55 +- 0.09 mm: a confident wrong number, from a few points along its rim. Its outline gives 34.84 mm (D11).

**Four sources of uncertainty**, added as squares:

- **Surface.** Thousands of points do not make a face exact to a micrometre, because neighbours share their error. So
  the face is divided into 5 mm cells, and the spread of the cells' means counts. With 5 mm cells, 94 % of the errors on
  a made-up part are within two standard deviations. With 2 mm it is 87 %, so that would be too optimistic. On the real
  bar the estimate stops growing at 4 to 6 mm as well.
- **Cameras.** Everything is solved six more times, each time without a sixth of the points. How much a dimension moves
  between these solutions is its uncertainty (jackknife): 0.003 mm or less.
- **Scale.** 0.1 %, from the stretched print of the checkerboard (D5).
- **Turntable.** 0.05 mm for every distance that starts at the side the part stands on (D13).

**Not included** are errors that stereo makes in the same way everywhere on a surface, for example on translucent
plastic. They cannot be seen in the data itself, only against another method.

## D10. Testing the uncertainty by repeating the measurement

A stated uncertainty is a prediction: measure again, and the results will scatter by this much. `tools/repeat.py` checks
it with six measurements of the steel bar.

- **What is repeated.** Everything after taking the photos: cameras, scale, surface, alignment and fits. No photo is used
  twice, and in the second scan the bar stands on its other end.
- **How it is compared.** The scatter is divided by the stated uncertainty, which metrologists call the Birge ratio. A
  value of 1 is exactly as stated, more is too optimistic. The result is 0.8, 0.6 and 0.7. It is probably below 1 because
  the waviness of a real face counts as uncertainty, although it is the same every time.
- **Between the scans** the results differ by 0.004 to 0.012 mm, more than between the groups of one scan. The stated
  uncertainty covers this too, but two scans are few.
- **What it cannot show.** Errors that are the same every time, above all the scale, because every scan uses the same
  checkerboard. Only surface and cameras are compared here, and the full uncertainty in D9 is larger. Repeatability is
  not accuracy.

## D11. Outlines, and where exactly an edge is

Stereo compares texture. Where there is none, or where it does not turn with the part, the outline is still there.

- **From an outline to surface points.** A line of sight through the outline touches the part. For a cylinder, the point
  of touch is where the line comes closest to the axis. These points go through the same fit and the same uncertainty as
  those from stereo (D9). The fit moves the axis a little, so both are repeated.
- **What an edge is.** Edges are blurred. The true edge is where the light is halfway between both sides, but in light,
  not in the values of the photo. Taken from the stored values, bright things look too large.
- **Calibration on the checkerboard.** Its edges run straight between solved corners, yet they are found beside these
  lines, for two reasons. The ink spreads, which is the same distance everywhere on the turntable: 0.036 and 0.046 mm in
  the two scans measured this way. And the camera's tone curve shifts an edge, which is about the same number of pixels
  everywhere. The cameras see the squares at very different sizes, so the two can be told apart. The right tone curve is the
  one that leaves no shift in pixels: a power of 1.81 and 1.88 on top of the sRGB curve.
- **Uncertainty.** 0.2 px for every outline. That is twice the disagreement between the cameras after the calibration
  (0.09 px), because a part is not a checkerboard: other material, other blur. It is 0.026 mm in a diameter.
- **When it counts.** One side of the edge has to be bright and the other dark, as in the calibration: the gear before the
  dark turntable, the rod before the white wall. Before the turntable the rod has no usable outline, because at such a flat
  angle metal mirrors what is behind it. The points must also cover at least 30 of 36 directions around the axis.
- **Not for flat metal faces.** They mirror the wall over their full depth when seen along the surface. On the steel bar
  this made the outline too narrow, so flat faces are left to stereo.
- **A check, not an average.** Where both methods work, both results are printed.
- **Shiny parts and the camera solution.** Tracked points on the rod mostly follow reflections and spoil the solution. The
  rod therefore takes the top camera's lens from the bar's scan, as the gear does (D4).

## D12. The CAD model in the photos

Outlines of single round faces (D11) give diameters, but no heights and no holes. Fitting the whole model gives all of them.

- **Which edges.** Those between a facet that faces the camera and one that does not. Seen from the camera they form the
  model's outline. A depth map of the model tells which of them are hidden. Inner edges, white against white on the gear,
  are not used.
- **Not at corners.** Blur makes corners look rounder than they are. An edge counts only where the model's outline runs
  straight for 5 px to both sides.
- **The faces may move.** With a rigid model, a part that differs from its CAD model pulls the fit in all directions. So
  every face may lie further out or further in: the listed flat and round faces, and every other connected piece, such as a
  chamfer or one side of a tooth. One common offset for all small pieces was tried first and was worse, because it applied
  the slimmer teeth to the chamfers as well.
- **Solved together.** Position (6 unknowns) and all offsets, by robust least squares over all photos. Then the edges are
  searched again from the better position, six times in total. A weak pull towards the CAD model holds what the photos do
  not show.
- **What is reported.** A face counts if the scatter of its edges leaves less than 0.005 mm of uncertainty. The gear's screw
  hole does not reach that. How much the cameras disagree about a face is part of its uncertainty; for the gear this shows the
  taper of its teeth.
- **The start** comes from the surface points (D8). It was off by 1.4 degrees for the gear. More than 3 degrees would end
  up on the next tooth, which is the same gear, except for its screw hole.

## D13. The side the part stands on

It is hidden in every photo. The turntable's surface beside the part stands in for it, but that surface is not flat: near its
centre it goes up and down by 0.1 to 0.3 mm. In each scan all five cameras see the same shape on their own, so it is real and
not an effect of the lenses.

- **Checked without the turntable.** The bar's second scan shows its other end, and the texture of its sides joins the two
  scans. The length found this way is 0.05 mm more than the height above the turntable, in both scans. This became the
  uncertainty of the turntable.
- **Repeating the measurement did not show it** (D10): the height came out the same six times, and was wrong by the same
  0.05 mm every time.
- **Better where possible.** The height of the gear's hub above its toothed part needs no turntable, so such steps between
  parallel faces are listed as well.

## D14. Comparing with 3D scans

- **Why other objects.** A CAD model says how a part should be, not how it is: the rod is 0.11 mm thinner than its model. To test
  the stereo itself, the true surface has to be known.
- **Why DTU.** It is the best-known benchmark for this task. Its cameras are given, so it tests the stereo alone. The turntable
  calibration is tested elsewhere: on made-up rigs (D4), between cameras, and by repeated scans (D10).
- **The benchmark's rules** are written again in Python from its Matlab code: which points count, how dense they are, and which
  distances are left out. They are tested on made-up clouds. The published results of the other methods go through the same code.
- **Settings.** The same as for our own scans, except for one: depths may differ by 1.5 pixels, which is 0.32 mm here and 0.2 mm
  there. Nothing was changed after seeing the results.
- **OpenMVS is better here,** by 0.05 to 0.08 mm. It finds more of the surface and makes fewer mistakes. On the steel bar it was the
  other way round, because our smaller patches keep the edges (D7).
