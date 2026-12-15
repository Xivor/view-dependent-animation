#include "SkinningController.h"

string type_str(SkinningWeightInfo const &) {
  return "skinning weight info";
}


ostream &operator<<(ostream &s, SkinningWeightInfo const &weightInfo) {
  s << weightInfo.jointIndex << " " << weightInfo.weight;
  return s;
}
