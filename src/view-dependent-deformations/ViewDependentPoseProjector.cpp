#include "ViewDependentPoseProjector.h"

#include <Eigen/QR>
#include <cmath>

// TODO used for fabrik and error reprojection in main.cpp (maybe move it to a different place?)
bool ViewDependentPoseProjector::closestPointOnRay(const Eigen::Matrix<double, 3, 4> &P, const glm::vec2& imagePoint, const glm::vec3& currentEndEffector, glm::vec3& target) {
  const double u = imagePoint.x;
  const double v = imagePoint.y;

    // Current end-effector position in model space.
    Eigen::Vector3d E(currentEndEffector.x, currentEndEffector.y, currentEndEffector.z);
    Eigen::Matrix<double, 2, 3> A;
    A.row(0) = P.block<1, 3>(0, 0) - u * P.block<1, 3>(2, 0);
    A.row(1) = P.block<1, 3>(1, 0) - v * P.block<1, 3>(2, 0);
    Eigen::Vector2d b;
    b(0) = u * P(2, 3) - P(0, 3);
    b(1) = v * P(2, 3) - P(1, 3);

    // We minimize ||X - E||^2 subject to A*X = b.
    // Using:
    // X = E + A^T * (A*A^T)^-1 * (b - A*E)
    // CompleteOrthogonalDecomposition provides a
    // numerically robust minimum-norm solution.
    Eigen::CompleteOrthogonalDecomposition<Eigen::Matrix<double, 2, 3>> cod(A);
    if (cod.rank() < 2) return false;
    Eigen::Vector2d rhs = b - A * E;
    Eigen::Vector3d correction = cod.solve(rhs);
    if ((A * correction - rhs).norm() > 1e-7) return false;
    Eigen::Vector3d X = E + correction;

    Eigen::Vector4d Xh(X.x(), X.y(), X.z(), 1.0);
    Eigen::Vector4d Eh(E.x(), E.y(), E.z(), 1.0);
    Eigen::Vector3d projectedTarget = P * Xh;
    Eigen::Vector3d projectedCurrent = P * Eh;
    if (std::abs(projectedTarget.z()) < 1e-10 || std::abs(projectedCurrent.z()) < 1e-10) return false;

    // solution behind camera
    if (projectedTarget.z() * projectedCurrent.z() <= 0.0) return false;
    double projectedU = projectedTarget.x() / projectedTarget.z();
    double projectedV = projectedTarget.y() / projectedTarget.z();
    double reprojectionError = std::hypot(projectedU - u, projectedV - v);
    if (reprojectionError > 1e-5) return false;

    target = glm::vec3(static_cast<float>(X.x()), static_cast<float>(X.y()), static_cast<float>(X.z()));

    return true;
}
