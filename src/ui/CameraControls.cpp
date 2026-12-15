#include "CameraControls.h"
#include <imgui.h>
#include "core/MegaWindowContext.h"
#include "core/Window.h"
#include "scene/CameraController.h"
#include "GLFW/glfw3.h"
#include "scene/Scene.h"
#include "scene/CameraAnimator.h"
#include "view-dependent-deformations/CameraRecoveryController.h"


void CameraControls::draw(const Window& window, int drawCalls) {
    (void)drawCalls;
    MegaWindowContext* ctx =
        static_cast<MegaWindowContext*>(
            glfwGetWindowUserPointer(window.handle())
        );
    if (!ctx || !ctx->scene)
        return;
    ImGui::Begin("Camera Controls");

    Camera& cam = ctx->scene->main_camera;

    if (!cam.useRecoveredIntrinsics) {
      ImGui::InputFloat("Camera FOV", &cam.fov, 1.0f, 10.0f, "%.1f");
    } else {
      ImGui::TextDisabled("Using DLT camera intrinsics");
    }

    ImGui::SliderFloat("Transition duration", &transitionDuration, 0.1f, 5.0f);

    ImGui::Checkbox("Use RANSAC", &useRansac);
    if (ImGui::Checkbox("Use DLT camera intrinsics", &useDLTIntrinsics)) {
      if (cam.hasRecoveredIntrinsics) cam.useRecoveredIntrinsics = useDLTIntrinsics;
    }

    ImGui::Separator();

    if (ctx->cameraRecoveryController && ctx->cameraAnimator) {
        if (ImGui::Button("Recover camera (DLT)")) {
          ctx->cameraRecovered = ctx->cameraRecoveryController->recoverDLT(
            cam, *ctx->cameraAnimator, transitionDuration,
            useDLTIntrinsics
          );
        }
        if (ImGui::Button("Recover camera (PnP)")) {
          ctx->cameraRecovered = ctx->cameraRecoveryController->recoverPnP(
            cam,
            *ctx->cameraAnimator,
            transitionDuration,
            useRansac
          );
        }
        if (ctx->cameraAnimator->isActive()) {
            if (ImGui::Button("Stop camera transition")) {
                ctx->cameraAnimator->cancel();
            }
        }
    }
    else {
        ImGui::TextDisabled("Camera recovery unavailable");
    }
    ImGui::End();
}
