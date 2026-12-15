#pragma once

#include <Eigen/Dense>
#include <glm/glm.hpp>

class ViewDependentPoseProjector {
public:
  static bool closestPointOnRay(const Eigen::Matrix<double, 3, 4> &P, const glm::vec2 &imagePoint, const glm::vec3 &currentEndEffector, glm::vec3& target);
};
