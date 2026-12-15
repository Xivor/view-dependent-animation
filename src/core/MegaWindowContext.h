#pragma once


#include "ui/CameraControls.h"
class CameraAnimator;
class CameraRecoveryController;
class CameraController;
struct Scene;
class SelectionManager;
class Renderer;
class Window;

struct MegaWindowContext {
  Renderer* renderer = nullptr;
  SelectionManager* selectionManager = nullptr;
  Window* window = nullptr;
  Scene* scene = nullptr;
  CameraController* cameraController = nullptr;
  CameraAnimator* cameraAnimator = nullptr;
  CameraRecoveryController* cameraRecoveryController = nullptr;

  bool cameraRecovered = false;
};
