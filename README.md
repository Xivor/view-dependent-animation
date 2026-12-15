# View-dependent Animation

A semi-automatic view-dependent deformation pipeline for a custom OpenGL rendering engine.

![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![OpenGL](https://img.shields.io/badge/OpenGL-4.6-5586A4?logo=opengl&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-%E2%89%A5%203.11-064F8C?logo=cmake&logoColor=white)
![License](https://img.shields.io/badge/license-Apache%202.0-blue)

https://github.com/user-attachments/assets/a70ca6a1-c88e-4d2b-a083-b625bd6c7228

## Overview

This is a fork of a [computer graphics end-of-year project](https://github.com/msenart/stylized-animation) (IGR — Image, Graphics, Realtime) built from scratch in C++ and OpenGL 4.6. The engine was adapted to integrate our proposed pipeline for semi-automatic view-dependent deformations, done as part of our Computer Vision course (CSC_51073_EP). The pipeline consists in extracting information from a single reference stylized drawing of a 3D articulated character to both find a camera that generates the depicted view, as well as deform the mesh to fit the stylization portrayed in the drawing. Each one of us was responsible for one part of the pipeline:

| Component | Description | Author |
| --- | --- | --- |
| **Camera Recovery Engine** | Test two distinct Computer Vision techniques to find a camera that best describes the character's joints in the 2D drawing | **Francisco de Castro Leal Henriques** |
| **Deformation Engine** | Find keypoints and their correspondence in both the image and the 3D mesh, and deform the mesh to fit the stylization of the drawing | **Pedro Nascimento Coêlho** |

### Dataset

The dataset used for this project was [3DBiCar](https://gaplab.cuhk.edu.cn/projects/RaBit/dataset.html), which was developed for the paper [_RaBit: Parametric Modeling of 3D Biped Cartoon Characters With a Topological-Consistent Dataset_](https://openaccess.thecvf.com/content/CVPR2023/html/Luo_RaBit_Parametric_Modeling_of_3D_Biped_Cartoon_Characters_With_a_CVPR_2023_paper.html). It is a wide set of biped cartoon characters, containing 1500 articulated 3D models, in which 770 are based on 2D drawings. The models were made up using a base model by changing a set of parameters $\beta$ and $\Theta$, related to the skinning weights and joint angles respectively. For this reason, the data is separated in two parts:

- the base model data, containing:
  - the array of joint locations
  - the skinning weights of all vertices
  - the 3D base model and other general parameters about the object
- the character specific data, containing:
  - the image of the original source of the character
  - the mask that crops only the character in the image
  - the list of keypoints annotations in the drawing related to the 3D model joints
  - the 3D model object T-posed
  - the 3D model object posed similarly as in the drawing
  - the 3D model texture
  - the arrays of $\beta$ and $\Theta$ parameters

## Features implemented

- **DLT and PnP camera retrieval** - Two distinct methods to retrieve the camera's position and orientation, each one with its strengths and weaknessess, to match the view depicted in the reference image. A interactive user interface was created to use both methods with some parameter tuning and smooth camera transitions.

- **Keypoints Matching** - In the [Find_matches.ipynb](jupyter_notebooks/Find_matches.ipynb) a pipeline uses [DIFT](https://github.com/Tsingularity/dift) approach with a proposed metric for semantic correspondence between points in a screenshot of the 3D model and the 2D drawing, automatically proposing pairs of deformation keypoints. The user can also directly add and remove pairs of keypoints in the interactive widget.

- **Deformation** - The pairs of keypoints are projected in space using the camera found (blue points are the orignal points on the mesh and red points are the target points for deformation). By pressing key *P*, Laplacian surface editing is applied to deform the mesh. The general weight of the constraints used for the Laplace editing can also be chosen by the user in a interactive slider.


## Getting started

### Prerequisites

- A C++17 compiler and [CMake](https://cmake.org/) ≥ 3.11
- A GPU/driver supporting OpenGL 4.6
- OpenGL development libraries and headers
- [FFMPEG](https://ffmpeg.org/) on your `PATH` — optional, only needed for video capture

The CMake configuration itself has no OS-specific logic (all dependencies — GLFW, GLAD, GLM, Assimp, ImGui, cxxopts, stb — are fetched and built automatically by CMake). The application code does, however, rely on POSIX APIs (`unistd.h`, `popen`/`pclose` for the FFMPEG pipe), so it builds out of the box on Linux, macOS, and on Windows through a POSIX-compatible toolchain such as MinGW-w64/MSYS2 or WSL. Native MSVC would need `_popen`/`_pclose` substitutions.

**Third-party libraries** - the project uses CMake's FetchContent mechanism to automatically download and build most of its third-party dependencies during configuration. These include:

- GLFW — window and input management.
- GLAD — OpenGL function loading.
- GLM — mathematics library.
- Assimp — 3D model importing.
- Dear ImGui — graphical user interface.
- Eigen — linear algebra.
- OpenCV — computer vision and camera recovery.
- cnpy — NumPy file loading.
- stb — image loading.
- cxxopts — command-line argument parsing.

### Build & run

```sh
cmake -B build
cmake --build build
cd build && make && cd ..
./stylize-animation
```

(`make_and_run.sh` wraps the same steps for a quick debug build.)

Shaders and assets are loaded relative to the working directory, and the built binary is copied to the repository root as part of the build — always run `./stylize-animation` from the repository root, as shown above.

## Usage

### Command-line options

| Flag | Description |
| --- | --- |
| `-s`, `--save-video` | Pipe every rendered frame to FFMPEG and save it as `output.mp4` |
| `-H`, `--headless` | Don't open a window; useful combined with `--save-video` to render offscreen |
| `-f`, `--frames <n>` | Stop after generating `n` frames (default: run indefinitely) |
| `-t`, `--target-fps <n>` | Fix the simulated timestep to `n` fps instead of wall-clock delta time, for deterministic/frame-accurate captures |
| `-h`, `--help` | Show usage |
| `-c`, `--character` | Select a specific character from the dataset |

Render 300 frames at a fixed 60 fps, headless, into `output.mp4`:

```sh
./stylize-animation --headless --save-video --frames 300 --target-fps 60
```

### Controls

| Input | Action |
| --- | --- |
| **F1** | Toggle camera control (captures the mouse for looking around) |
| Mouse look + **WASD** | Move the camera while camera control is enabled (**Space** / **Left Shift** for up/down) |
| **F2** | Reload all shaders from disk |
| **F3** | Pause / resume the animation |
| **F4** | Hide / show the UI |
| Left click on a mesh | Select it and inspect/swap its shaders or animation |
| **F5** | Return mesh to initial undeformed state |
| **F6** | Toggle wireframe visualization |
| **P** | Take screenshot of current frame (used for mesh deformation) |
| **K** | Toggle keypoint visibility |
| **M** | Move vertices to their target position in the view-dependent deformation pipeline |

While the UI is visible, some ImGui windows are available:

- **Console** — filterable log output (Info / Warn / Error, with search)
- **Render Stats** — FPS, draw calls, object/light/mesh counts, camera info, and the Kuwahara filter toggle
- **Shaders** — every loaded shader pipeline with its compile status, and a one-click reload-all
- **Camera Controls** - recover camera with DLT and PnP, and adjust parameters for both

### Pipeline Tutorial

To use our pipeline, follow these instructions:

1. Run the program selecting one of the available meshes at `assests/RaBit` (use option `-c <character_number>`, replacing `<character_number>` by the number of its folder. Ex: `./make_and_run -c 100`)

2. Choose a camera retrieval method by clicking on the ImGui menu

3. (Optional step) Take a screenshot and project the points with `P`. It is recommended to press `K` to see the point correspondences in the screen, as this step can take some time.

4. (Optional step) The matches are already generated and stored in `assets/`(character id), but if you want to regenerate this file with new matches, run the [Find_matches.ipynb](jupyter_notebooks/Find_matches.ipynb) notebook (run on Google Colab as a suggestion, and as oriented, restart the session after the first cell to make the "widget" command works). In the "Load images" cell follow the instructions loading the model screenshot taken, then edit the matches in the widget with the images if you want, and finally click in "Export" to export the new "matches.txt" file.

5. Once in the program with the "matches.txt" file set in the character's folder, use command `M` to deform the mesh and apply the stylization.

## Project structure

```
src/
├── core/       window, logging, asset management
├── scene/      camera, transforms, lights, cinematic timeline
├── renderer/   render pipeline/passes, meshes (static/animated/smear), shader management
└── ui/         ImGui panels (console, stats, selection)
shaders/        GLSL sources for the hybrid, KAF and final render passes
docs/           background papers that motivated each technique
assets/         meshes, textures and cached SMEAR motion deltas
```

## References

- *A system for view-dependent animation* (2004)
- *EPnP: An accurate O (n) solution to the PnP problem* (2009)
- *Pose estimation with unknown focal length using points, directions and lines* (2013)
- *Fast Explicit Diffusion for Accelerated Features in Nonlinear Scale Spaces* (2013)
- *Laplacian surface editing* (2004)
- *RaBit: Parametric Modeling of 3D Biped Cartoon Characters with a Topological-consistent Dataset* (2023)

A [tutorial on skeletal animation with Assimp](https://www.youtube.com/watch?v=r6Yv_mh79PI) was also used as a starting point for the animation pipeline.

## Acknowledgments

Test/demo character rigs and animations under `assets/meshes/` (Mixamo-style FBX rigs, the "Tai Lung" model, and the 3DBiCar models) are third-party assets included for research and demonstration purposes only.
