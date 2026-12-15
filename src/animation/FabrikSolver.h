#pragma once

#include "Skeleton.h"

class FabrikSolver {
public:
    bool solve(Skeleton& skeleton, int rootJointId, int endJointId, const glm::vec3& targetPosition, int maxIterations = 20, float tolerance = 0.001f);
};
