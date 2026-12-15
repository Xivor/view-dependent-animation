#pragma once

#include <ui/SelectionManager.h>

struct Scene;
class Window;

class CameraControls {

public:
void draw(const Window& window, int drawCalls);

  private:
    float transitionDuration = 1.5f;
    bool useRansac = false;
    bool useDLTIntrinsics = true;
};
