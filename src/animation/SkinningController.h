#pragma once
#include "glm/ext/matrix_float4x4.hpp"
#include <ostream>
#include <string.h>
#include <vector>

using namespace std;

struct SkinningWeightInfo {
  int jointIndex; // local rig index, not skeleton-file joint ID
  float weight;
};

string type_str(SkinningWeightInfo const& );
ostream& operator<<(ostream& s, SkinningWeightInfo const& weightInfo);

class SkinningController {
public:
  vector<vector<SkinningWeightInfo>> vertexToJointDependence; // vertexToJointDependence[k_vertex][k_dependence] -> for each vertex, list of dependent joints
  vector<glm::mat4> inverseBindMatrices;
  vector<int> rigIndexToSkeletonIndex; // correspondence between index of local
                                       // joint (for a given mesh) and index of
                                       // global skeleton structure (ex:
                                       // character's arms are influenced by
                                       // skeleton joints 14, 15, and 16, but locally they are joints 0, 1 and 2)
  glm::mat4 globalBindMatrix;
};
