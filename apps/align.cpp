// Finds how a measured part has to be moved to lie on its CAD model.
//
//   align <points.txt> <model.stl> <pose.txt>
//
// points.txt: x y z per line, in mm, as the part stands on the turntable (z up). pose.txt receives the 4 x 4 matrix
// from the part to the CAD model.
#include <cstdio>
#include <fstream>

#include "align.hpp"

int main(int argc, char** argv) {
  if (argc != 4) {
    fprintf(stderr, "usage: align <points.txt> <model.stl> <pose.txt>\n");
    return 1;
  }
  std::vector<mvi::Vec3> points;
  std::ifstream in(argv[1]);
  double x, y, z;
  while (in >> x >> y >> z) points.push_back({x, y, z});
  const mvi::Alignment a = mvi::align_to_cad(points, mvi::sample_stl(argv[2], 300000));
  printf("%.1f %% of %zu points within 0.3 mm of the CAD surface\n", 100 * a.fit, points.size());
  std::ofstream(argv[3]) << a.cad_from_part.matrix() << "\n";
}
