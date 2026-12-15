#include "DistanceBasedWeightGenerator.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

DistanceBasedWeightGenerator::DistanceBasedWeightGenerator(int maxInfluences, float exponent): m_maxInfluences(std::max(1, maxInfluences)), m_exponent(exponent) {
    if (m_exponent <= 0.0f)
        throw std::invalid_argument("Skinning weight exponent must be positive.");
}

float DistanceBasedWeightGenerator::pointSegmentDistSquared(const glm::vec3& point, const glm::vec3& a, const glm::vec3& b) {
    glm::vec3 ab = b - a;
    float lengthSquared = glm::dot(ab, ab);
    float t = 0.0f;
    if (lengthSquared > 1e-12f) {
        t = glm::dot(point - a, ab) / lengthSquared;
        t = glm::clamp(t, 0.0f, 1.0f);
    }
    glm::vec3 closestPoint = a + t * ab;
    return glm::dot(point - closestPoint, point - closestPoint);
}

SkinningController DistanceBasedWeightGenerator::generate(const std::vector<glm::vec3>& bindPositions, const Skeleton& skeleton) const {
    if (bindPositions.empty())
        throw std::runtime_error("Cannot generate skinning weights for an empty mesh.");
    const int jointCount = static_cast<int>(skeleton.size());
    if (jointCount == 0)
        throw std::runtime_error("Cannot generate skinning weights for an empty skeleton.");
    if (skeleton.bindGlobal.size() != jointCount || skeleton.parentIndex.size() != jointCount) {
        throw std::runtime_error("Skeleton bind transforms or hierarchy are inconsistent.");
    }
    constexpr float epsilon = 1e-6f;
    struct Candidate {
        float distanceSquared;
        int rigIndex;
    };
    SkinningController controller;

    // For the current single-mesh implementation,
    // every skeleton joint is available to the mesh.
    // This is an identity mapping.
    controller.rigIndexToSkeletonIndex.resize(jointCount);
    controller.inverseBindMatrices.resize(jointCount);
    for (int j = 0; j < jointCount; ++j) {
        controller.rigIndexToSkeletonIndex[j] = j;
        controller.inverseBindMatrices[j] = glm::inverse(skeleton.bindGlobal[j]);
    }
    controller.globalBindMatrix = glm::mat4(1.0f);
    controller.vertexToJointDependence.resize(bindPositions.size());
    for (std::size_t vertexIndex = 0; vertexIndex < bindPositions.size(); ++vertexIndex) {
        const glm::vec3& vertex = bindPositions[vertexIndex];
        std::vector<Candidate> candidates;
        candidates.reserve(jointCount);
        for (int joint = 0; joint < jointCount; ++joint) {
            int parent = skeleton.parentIndex[joint];
            float distanceSquared;
            if (parent >= 0) {
                if (parent >= jointCount)
                    throw std::runtime_error("Invalid skeleton parent index.");
                glm::vec3 parentPosition = glm::vec3(skeleton.bindGlobal[parent][3]);
                glm::vec3 jointPosition = glm::vec3(skeleton.bindGlobal[joint][3]);
                distanceSquared = pointSegmentDistSquared(vertex, parentPosition, jointPosition);
            } else {
                // Root joint: use its position as a point.
                glm::vec3 rootPosition = glm::vec3(skeleton.bindGlobal[joint][3]);
                distanceSquared = glm::dot(vertex - rootPosition, vertex - rootPosition);
            }
            candidates.push_back({distanceSquared, joint});
        }
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
                return a.distanceSquared < b.distanceSquared;
            }
        );

        const int influenceCount = std::min(m_maxInfluences, static_cast<int>(candidates.size()));
        const float minimumDistance = std::sqrt(candidates.front().distanceSquared);
        float totalWeight = 0.0f;

        for (int k = 0; k < influenceCount; ++k) {
            const Candidate& candidate = candidates[k];
            const float distance = std::sqrt(candidate.distanceSquared);
            // The closest candidate receives weight 1
            // before normalization.
            const float ratio = (minimumDistance + epsilon) / (distance + epsilon);
            const float weight = std::pow(ratio, m_exponent);
            controller.vertexToJointDependence[vertexIndex].push_back({
                    candidate.rigIndex,
                    weight
                }
            );
            totalWeight += weight;
        }

        if (totalWeight <= epsilon) throw std::runtime_error("Invalid total skinning weight.");
        for (SkinningWeightInfo& influence : controller.vertexToJointDependence[vertexIndex]) {
            influence.weight /= totalWeight;
        }
    }

    return controller;
}
