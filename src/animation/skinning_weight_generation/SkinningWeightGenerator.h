#pragma once
#include "animation/SkinningController.h"
#include "renderer/Mesh.h"
#include "animation/Skeleton.h"
#include "renderer/RiggedMesh.h"


// base class for the skinning weight generation strategy
class SkinningWeightGenerator {
public:
  virtual ~SkinningWeightGenerator() = default;
  virtual SkinningController generate(const std::vector<glm::vec3>& bindVertexPositions, const Skeleton& skeleton) const = 0;
};
