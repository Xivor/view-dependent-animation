#pragma once

#include <glm/glm.hpp>

#include <vector>
#include <string>
#include <unordered_map>


struct Skeleton {
    // Transformation from joint-local to parent coordinates
    std::vector<glm::mat4> jointLocal;
    // Transformation from joint-local to model coordinates
    std::vector<glm::mat4> jointGlobal;
    // Joint-local to parent coordinates in bind pose
    std::vector<glm::mat4> bindLocal;
    // Joint-local to model coordinates in bind pose
    std::vector<glm::mat4> bindGlobal;
    // Inverse of bindGlobal, used by LBS
    std::vector<glm::mat4> inverseBindGlobal;
    // -1 means root.
    std::vector<int> parentIndex;
    std::vector<std::vector<int>> childrenIndex;
    // Original joint IDs and names
    std::vector<int> jointIds;
    std::vector<std::string> jointNames;
    // Original ID -> index in the arrays
    std::unordered_map<int, int> idToIndex;
    std::vector<int> roots;

    int size() const;
    bool loadFromFile(const std::string& path, bool modelSpaceJoints = true);
    void resetToBindPose();
    void updateLocalToGlobal();
    void updateGlobalToLocal();
    int findJoint(int originalId) const;
    const std::vector<int>& child(int jointIndex) const;
};
