#include "Skeleton.h"

#include <glm/gtc/matrix_transform.hpp>

#include <fstream>
#include <sstream>
#include <functional>
#include <iostream>


int Skeleton::size() const {
    return static_cast<int>(jointLocal.size());
}


int Skeleton::findJoint(int originalId) const {
    auto it = idToIndex.find(originalId);
    if (it == idToIndex.end()) return -1;
    return it->second;
}


const std::vector<int>& Skeleton::child(int jointIndex) const {
    static const std::vector<int> empty;
    if (jointIndex < 0 || jointIndex >= static_cast<int>(childrenIndex.size())) {
        return empty;
    }
    return childrenIndex[jointIndex];
}


bool Skeleton::loadFromFile(const std::string &path, bool modelSpaceJoints) {
    struct JointRecord {
        int id;
        int parentId;
        glm::vec3 position;
        std::string name;
    };
    std::vector<JointRecord> records;
    std::ifstream file(path);
    if (!file.is_open()) {
        std::cerr << "Cannot open skeleton file: " << path << std::endl;
        return false;
    }

    std::string line;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#')
            continue;
        std::stringstream ss(line);
        JointRecord record;
        float x, y, z;
        if (!(ss >> record.id >> record.parentId >> x >> y >> z >> record.name)) {
            continue;
        }
        record.position = glm::vec3(x, y, z);
        if (idToIndex.count(record.id)) {
            std::cerr << "Duplicate joint ID: " << record.id << std::endl;
            return false;
        }
        idToIndex[record.id] = static_cast<int>(records.size());
        records.push_back(record);
    }
    if (records.empty()) return false;

    int N = static_cast<int>(records.size());
    jointLocal.resize(N);
    jointGlobal.resize(N);
    bindLocal.resize(N);
    bindGlobal.resize(N);
    inverseBindGlobal.resize(N);
    parentIndex.resize(N);
    childrenIndex.resize(N);
    jointIds.resize(N);
    jointNames.resize(N);

    roots.clear();
    for (int i = 0; i < N; ++i) {
        const JointRecord& record = records[i];
        jointIds[i] = record.id;
        jointNames[i] = record.name;
        if (record.parentId == -1) {
            parentIndex[i] = -1;
            roots.push_back(i);
        }
        else {
            int parent = findJoint(record.parentId);
            if (parent < 0) {
                std::cerr << "Missing parent for joint " << record.id << std::endl;
                return false;
            }
            parentIndex[i] = parent;
            childrenIndex[parent].push_back(i);
        }
        bindGlobal[i] = glm::translate(glm::mat4(1.0f), record.position);
    }
    if (roots.size() != 1) {
        std::cerr << "Expected exactly one skeleton root\n";
        return false;
    }
    for (int i = 0; i < N; ++i) {
        int parent = parentIndex[i];
        if (parent == -1) {
            bindLocal[i] = bindGlobal[i];
        }
        else {
            bindLocal[i] = glm::inverse(bindGlobal[parent]) * bindGlobal[i];
        }
    }
    resetToBindPose();
    for (int i = 0; i < N; ++i) {
        inverseBindGlobal[i] = glm::inverse(bindGlobal[i]);
    }
    std::cout << "Skeleton loaded: " << N << " joints" << std::endl;
    return true;
}


void Skeleton::resetToBindPose() {
    jointLocal = bindLocal;
    updateLocalToGlobal();
}


void Skeleton::updateLocalToGlobal() {
    int N = size();
    std::vector<int> state(N, 0);
    std::function<void(int)> update =
        [&](int i) {
            if (state[i] == 2)
                return;
            if (state[i] == 1) {
                throw std::runtime_error("Cycle detected in skeleton hierarchy");
            }
            state[i] = 1;
            int parent = parentIndex[i];
            if (parent == -1) {
                jointGlobal[i] = jointLocal[i];
            }
            else {
                update(parent);
                jointGlobal[i] = jointGlobal[parent] * jointLocal[i];
            }
            state[i] = 2;
            for (int c : childrenIndex[i])
                update(c);
        };
    for (int i = 0; i < N; ++i) {
        update(i);
    }
}


void Skeleton::updateGlobalToLocal() {
  int N = size();
  for (int i = 0; i < N; ++i) {
    int parent = parentIndex[i];
    if (parent == -1) {
      jointLocal[i] = jointGlobal[i];
    }
    else {
      jointLocal[i] =
        glm::inverse(jointGlobal[parent])
        * jointGlobal[i];
    }
  }
}
