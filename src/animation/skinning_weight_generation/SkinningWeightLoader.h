#pragma once
#include "animation/SkinningController.h"

using namespace std;

// read weights from file
class SkinningWeightLoader {
public:
  SkinningController load(const string& path, const Skeleton& skeleton) const;
};
