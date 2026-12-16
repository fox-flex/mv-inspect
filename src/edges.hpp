// Fits the CAD model to the photos by its outline: where is the part, and how far are its faces from where the CAD model
// has them? Needs neither texture nor a surface cloud, only a rough start.
#pragma once
#include <array>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "features.hpp"
#include "outline.hpp"

namespace mvi {

// The CAD model as triangles that know which face they belong to. First come the flat and round faces of find_faces, then
// every other connected piece of surface, for example a chamfer or one side of a gear's tooth.
struct Model {
  struct Facet {
    std::array<int, 3> corner;
    Vec3 normal;
    int face;
  };
  struct Edge {
    int a, b;                  // corners
    std::array<int, 2> facet;  // on both sides
  };
  std::vector<Vec3> corners;
  std::vector<Facet> facets;
  std::vector<Edge> edges;
  std::vector<Face> faces;
  int face_count = 0;  // with the other pieces
};
Model load_model(const std::string& stl, const std::vector<Face>& faces);

// Where the part is, and how far each face lies outside (+) or inside (-) of the CAD model, in mm.
struct Placement {
  Eigen::Isometry3d table_from_cad = Eigen::Isometry3d::Identity();
  std::vector<double> offset;
};

// A point on an edge of the model that belongs to its outline in one photo.
struct OutlinePoint {
  int camera, step;
  Vec3 x, along;                 // in CAD coordinates: the point and the direction of the edge
  std::array<int, 2> face;       // on both sides of the edge, with their outward directions
  std::array<Vec3, 2> normal;
  Eigen::Vector2d pixel, across;  // where the photo has the edge, and the direction away from the part
  bool found;                     // false: no clear edge there
};

// Goes along the model's outline as this photo should show it, and finds the real edge beside each point. Leaves out the
// edges of one face, the one the part stands on: they lie in its own shadow.
std::vector<OutlinePoint> find_outline(const Model& model, const Placement& placement, int stands_on, const cv::Mat1b& photo,
                                       const Rig& rig, int camera, int step, double tone);

// Moves the model and its faces so that they pass through the found edges.
struct EdgeFit {
  double distance = 0;             // mm: typical distance between the model's outline and the found edges
  std::vector<double> scatter;     // mm: uncertainty of each face's offset from the scatter of the edges, large if it has few
  std::vector<double> by_cameras;  // mm: the same from how much the cameras disagree, 0 if only one sees the face
};
EdgeFit fit_to_outline(const Model& model, Placement& placement, const Rig& rig, const std::vector<OutlinePoint>& points);

}  // namespace mvi
