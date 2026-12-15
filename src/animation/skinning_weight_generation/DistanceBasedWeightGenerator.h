#pragma once
#include "animation/SkinningController.h"
#include "animation/skinning_weight_generation/SkinningWeightGenerator.h"


class DistanceBasedWeightGenerator : public SkinningWeightGenerator {
public:
    explicit DistanceBasedWeightGenerator(int maxInfluences = 4, float exponent = 2.0f);
  SkinningController generate(const std::vector<glm::vec3>& bindVertexPositions, const Skeleton& skeleton) const override;

  private:
    int m_maxInfluences;
    float m_exponent;
    static float pointSegmentDistSquared(const glm::vec3& point, const glm::vec3& a, const glm::vec3& b);
};
