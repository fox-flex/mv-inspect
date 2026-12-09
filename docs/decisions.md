# Design decisions

Short records of the choices that shaped the code, and why.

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
located twice, from one camera alone and from the next one alone: the heights agree to 0.2 % or better for all
cameras, 0.1 mm at the top of the bar. The gear has no texture. With and without the bar's lens, camera 5 sees
the gear's top 1.2 px (0.08 mm) apart, while the other cameras move by less than 0.1 px.

**Rejected.** Modelling the off-centre lens (tangential distortion). It fitted the turntable slightly better,
but moved camera 1's image centre by 800 px, and it did not improve anything at the height of the part.

## D5. Scale from the checkerboard, checked on the steel bar

Photos alone have no scale, so one length must be known. The checkerboard on the turntable is in every scan, and
its corners fit a regular grid to 0.10 mm (standard deviation per axis).

- **The size of its squares is an assumption.** MOADv2 does not document the print. One inch (25.4 mm) is the
  obvious size for a 24-inch turntable, and the steel bar confirms it: with this scale the bar measures
  16.01 x 9.99 mm, and its CAD model says 16 x 10 mm.
- **The print is not perfect.** It is 0.1 % too long in one direction and as much too short in the other, the
  same in both scans. The grid fit allows for that and takes the mean. So the scale is good to about 0.1 %, which
  is 0.06 mm on the largest dimension here, the 62 mm gear.

**Rejected.** Taking the scale from the bar. It would only exist in one scan, and there would be nothing left to
check it with.
