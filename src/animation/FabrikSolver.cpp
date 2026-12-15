#include "FabrikSolver.h"

#include <glm/gtx/quaternion.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>


bool FabrikSolver::solve(Skeleton& skeleton, int rootJointId, int endJointId, const glm::vec3& targetPosition, int maxIterations, float tolerance) {
    int root = skeleton.findJoint(rootJointId);
    int end = skeleton.findJoint(endJointId);

    if (root < 0 || end < 0) {
        std::cerr << "FABRIK: invalid joint ID\n";
        return false;
    }
    std::vector<int> chain;
    int current = end;
    while (current != -1) {
        chain.push_back(current);
        if (current == root) break;
        current = skeleton.parentIndex[current];
    }
    // The requested root must be an ancestor
    // of the requested end joint.
    if (chain.back() != root) {
        std::cerr << "FABRIK: root is not an ancestor of end\n";
        return false;
    }
    std::reverse(chain.begin(), chain.end());
    if (chain.size() < 2) return false;

    const int N = static_cast<int>(chain.size());

    std::vector<glm::vec3> positions(N);
    std::vector<glm::vec3> originalPositions(N);
    // Preserve original global transforms so that
    // we can reconstruct the joint orientations later.
    std::vector<glm::mat4> originalGlobal(N);
    for (int i = 0; i < N; ++i) {
        int jointIndex = chain[i];
        originalGlobal[i] = skeleton.jointGlobal[jointIndex];
        positions[i] = glm::vec3(originalGlobal[i][3]);
        originalPositions[i] = positions[i];
    }
    std::vector<float> boneLengths(N - 1);
    float totalLength = 0.0f;
    for (int i = 0; i < N - 1; ++i) {
        boneLengths[i] = glm::length(positions[i + 1] - positions[i]);
        totalLength += boneLengths[i];
    }
    if (totalLength < 1e-8f) return false;

    glm::vec3 rootPosition = positions.front();
    glm::vec3 rootToTarget = targetPosition - rootPosition;
    float targetDistance = glm::length(rootToTarget);

    if (targetDistance >= totalLength) {
        glm::vec3 direction;
        if (targetDistance > 1e-8f) {
            direction = rootToTarget / targetDistance;
        }
        else {
            direction = glm::normalize(originalPositions.back() - originalPositions.front());
        }

        for (int i = 0; i < N - 1; ++i) {
            positions[i + 1] = positions[i] + direction * boneLengths[i];
        }
    }
    else {
        for (int iteration = 0; iteration < maxIterations; ++iteration) {

            // backward pass
            positions.back() = targetPosition;
            for (int i = N - 2; i >= 0; --i) {
                glm::vec3 direction = positions[i] - positions[i + 1];
                float len = glm::length(direction);
                if (len < 1e-8f) {
                    direction = originalPositions[i] - originalPositions[i + 1];
                    len = glm::length(direction);
                }
                if (len < 1e-8f) return false;
                positions[i] = positions[i + 1] + (direction / len) * boneLengths[i];
            }

            // forward pass
            positions.front() = rootPosition;
            for (int i = 0; i < N - 1; ++i) {
                glm::vec3 direction = positions[i + 1] - positions[i];
                float len = glm::length(direction);
                if (len < 1e-8f) {
                    direction = originalPositions[i + 1] - originalPositions[i];
                    len = glm::length(direction);
                }
                if (len < 1e-8f) return false;
                positions[i + 1] = positions[i] + (direction / len) * boneLengths[i];
            }
            float error = glm::length(positions.back() - targetPosition);
            if (error < tolerance)
                break;
        }
    }

    for (int i = 0; i < N; ++i) {
        int jointIndex = chain[i];
        glm::quat rotation = glm::quat_cast(glm::mat3(originalGlobal[i]));
        // Every joint except the end joint has
        // a bone whose direction can determine
        // its updated global orientation.
        if (i < N - 1) {
            glm::vec3 oldDirection = originalPositions[i + 1] - originalPositions[i];
            glm::vec3 newDirection = positions[i + 1] - positions[i];
            float oldLength = glm::length(oldDirection);
            float newLength = glm::length(newDirection);
            if (oldLength > 1e-8f && newLength > 1e-8f) {
                oldDirection /= oldLength;
                newDirection /= newLength;
                glm::quat delta = glm::rotation(oldDirection, newDirection);
                rotation = glm::normalize(delta * rotation);
            }
        }
        skeleton.jointGlobal[jointIndex] = glm::translate(glm::mat4(1.0f), positions[i]) * glm::mat4_cast(rotation);
    }
    // Important: only update local transforms
    // belonging to joints in the solved chain.
    // Other branches should retain their local poses.
    for (int i = 0; i < N; ++i) {
        int jointIndex = chain[i];
        int parent = skeleton.parentIndex[jointIndex];
        if (parent == -1) {
          skeleton.jointLocal[jointIndex] = skeleton.jointGlobal[jointIndex];
        }
        else {
            skeleton.jointLocal[jointIndex] = glm::inverse(skeleton.jointGlobal[parent]) * skeleton.jointGlobal[jointIndex];
        }
    }
    skeleton.updateLocalToGlobal();
    return true;
}
