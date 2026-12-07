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
