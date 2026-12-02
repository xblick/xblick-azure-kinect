# Versions

*The node's [overview](README.md). Versions before 0.3.0 are described in the git history only.*

* **0.5.0** (prepared, not released) Durchblick 0.6 (`find_package(xblick 0.6)`) and the camera's own frames.

  Every topic is in the format of ROS 2 Lyrical on `rmw_zenoh`, and a node of 0.6 exchanges no data with programs
  of 0.5. The poses of the colour camera and the IMU go to ROS's global `/tf_static`, still rooted at the depth
  frame (was `<base>/tf_static`); the status goes to `/diagnostics` with the camera as its `hardware_id` and the
  serial number as the value `serial` (was `<base>/diagnostics` with the serial as `hardware_id`). The calibration
  record moved below the ROS domain: `xblick/<domain>/<base>/k4a_calibration` (was `<base>/k4a_calibration`);
  `query_calibration` asks there, and xblick-k4abt needs its 0.5.0.

  The frames are the camera's own, named after the base as ROS names a camera's frames: `--depth-frame-id`,
  `--color-frame-id` and `--imu-frame-id` default to `<base>_depth`, `<base>_color` and `<base>_imu` with `_` for
  `/` (`armar6/azurekinect`: `armar6_azurekinect_depth`, ...; were `AzureKinectDepthCamera`, `AzureKinectCamera`,
  `AzureKinectImu`, the nodes of the robot model). The robot's bridge links them to the robot model. `Node` refuses
  an empty depth or colour frame and names an empty IMU frame `<base>_imu`.

* **0.4.1** An optional install without a build: the Python wheel `xblick-azure-kinect` (README, Install).
  `tools/setup.sh` stays the way to build from source.

  - The wheel holds `xblick-azure-kinect` and `xblick-azure-kinect-parameters` with the same options as a CUDA
    build, `libk4a` and `libk4arecord` built from the Sensor SDK's MIT source (v1.4.2), and a CUDA module that
    loads nvJPEG and the CUDA runtime from NVIDIA's PyPI packages, its dependencies. It contains no depth engine and
    no NVIDIA file. `tools/build_wheel.sh` builds it in manylinux_2_28; the CI builds and checks it. Each GitHub
    release carries the wheel and the source code of the LGPL libraries in its `libk4a` (`publish.yml`).
  - `xblick-azure-kinect-setup` downloads Microsoft's package `libk4a1.4` 1.4.1 (pinned sha256), unpacks the depth
    engine into the node's cache directory and prints the `sudo` commands for the udev rule and missing system
    libraries. The wheel's node loads the depth engine from there. For a camera and for `--sdk-depth-to-color` it
    stops with one line naming the setup command when the engine is missing; a recording plays without it.
  - Changed, both builds: `color_rect` on the GPU comes from a CUDA kernel of this project instead of NPP. Its
    pixels are NPP's, bit for bit (docs/design.md). CUDA builds need the toolkit's `nvcc`, which CMake takes from
    `CUDAToolkit_ROOT`, and no longer NPP.
  - Changed: Microsoft's licence terms for the Sensor SDK are accepted explicitly before anything of Microsoft's
    packages is downloaded, in `tools/setup.sh` and in `xblick-azure-kinect-setup`: a typed `yes` at the question,
    `--accept-microsoft-license` or `XBLICK_ACCEPT_MICROSOFT_LICENSE=yes`. Without a terminal and without either,
    both stop with one line. The acceptance is recorded beside the unpacked package and asked once. Scripts that run
    `tools/setup.sh` without a terminal, also on a PC where it ran before, need the option or the variable now.
  - Changed, both builds: with `--cuda-device N`, the node checks the driver and the GPU before it opens its session
    and stops with one line that names what is missing and `--cuda-device none`. Before, the error came from the
    first CUDA call and said "CUDA driver version is insufficient" also when there was no driver.

* **0.4.0** Body tracking moved to the repository [xblick-k4abt](https://github.com/xblick/xblick-k4abt), which
  carries the history of its files and continues as xblick-k4abt 0.4.0. This repository builds the camera node, the
  parameter client and their tools only. The camera node's behaviour, streams, options, parameters and the
  calibration record (version 2) are unchanged; trackers of xblick-k4abt read the streams as before. Compatible with
  earlier clients: nothing on the wire changed.

  What is gone here, and where it is now:

  | What | 0.3.5 | 0.4.0 |
  | --- | --- | --- |
  | The program `xblick-k4abt` and its test `body_tracking` | built with `XBLICK_K4A_BODY_TRACKING` | xblick-k4abt; `-DXBLICK_K4A_BODY_TRACKING=ON` stops the configuration here |
  | CMake options `XBLICK_K4A_ONNXRUNTIME_DIR`, `XBLICK_K4A_CUDNN_DIR`, `XBLICK_K4A_TENSORRT_DIR`, `K4ABT_TEST_MODEL`, `K4ABT_TEST_PROCESSING` | here | xblick-k4abt, same names |
  | Target `xblick_k4a::xblick_k4abt`, header `body_tracking.hpp`, variable `xblick_k4a_BODY_TRACKING` | package `xblick_k4a` 0.3 | package `xblick_k4abt` 0.4 of xblick-k4abt, target `xblick_k4abt::xblick_k4abt` |
  | `tools/setup.sh --body-tracking`, `--untested-cuda13` | here | `tools/setup.sh` of xblick-k4abt; `--body-tracking` stops with a pointer there, `--untested-cuda13` is unknown |

  The CMake package `xblick_k4a` is 0.4 (`find_package(xblick_k4a 0.4)`); it has the target `xblick_k4a::xblick_k4a`
  and the variable `xblick_k4a_CUDA`. `tools/setup.sh` no longer warns about CUDA toolkits other than 12.8: the CUDA
  parts need a toolkit of version 12 or newer. Migration: body tracking is now a second clone,
  [xblick-k4abt](https://github.com/xblick/xblick-k4abt), with its own `tools/setup.sh`; its prerequisites live in
  `~/.cache/xblick/k4abt`. The files that `--body-tracking` downloaded to `~/.cache/xblick/azure-kinect/downloads`
  have the names that script expects and need not be downloaded again: its README (section "Moving from
  xblick-azure-kinect 0.3") has the commands that move them.

* **0.3.5** `tools/setup.sh --body-tracking --untested-cuda13` on a CUDA 13 toolkit takes the builds of ONNX Runtime
  1.31.1, cuDNN 9.15.0.58 and TensorRT 10.14.1.48 for CUDA 13, pinned with sha256. Without the option,
  `--body-tracking` needs a CUDA 12 toolkit. Compatible with earlier clients: nothing on the wire changed.
* **0.3.4** `tools/setup.sh` accepts a CUDA toolkit of version 12 or newer for the node's CUDA parts (nvJPEG, NPP, CUDA
  rings). `--body-tracking` still needs CUDA 12, because the pinned ONNX Runtime, cuDNN and TensorRT are builds for it. The package check accepts multiarch
  installs. Compatible with earlier clients: nothing on the wire changed.
* **0.3.3** `tools/setup.sh` sets the node up from scratch: it downloads the prerequisites at pinned
  versions with sha256 checksums into Durchblick's cache directory (`~/.cache/xblick/azure-kinect`), builds and tests
  the node in `build-setup/` and installs it in `install/` with `install/env.sh`. It uses no `sudo`. It prints the
  `apt` command for missing Ubuntu packages and the commands for the udev rule. Options: `--cuda`, `--no-gpu`,
  `--cuda-toolkit DIR`, `--body-tracking`. The README's install section uses it; docs/build.md lists every download
  with its source and terms and keeps the manual CMake build. New CMake option `XBLICK_K4A_CUDNN_DIR`: cuDNN 9 for
  body tracking through the RPATH, for CUDA toolkits without cuDNN. The `offline` test builds again without
  `XBLICK_K4A_CUDA` (its `color_rect` check was inside the CUDA-only part). The depth engine needs no
  `LD_LIBRARY_PATH` when the Sensor SDK keeps the layout of Microsoft's package.

* **0.3.2** `xblick-k4abt` keeps its TensorRT engine cache in the node's cache directory of Durchblick 0.5.5,
  `~/.cache/xblick/k4abt` (`xblick::cache_dir("k4abt")`; `XDG_CACHE_HOME` moves it to `$XDG_CACHE_HOME/xblick/k4abt`,
  `XBLICK_HOME` to `$XBLICK_HOME/cache/k4abt`), no longer in `~/.cache/xblick-k4abt` or
  `$XDG_CACHE_HOME/xblick-k4abt`. The first start builds the engine again (about 10 s), and the old directory can be
  deleted. `--tensorrt-cache DIR` still sets the directory explicitly. The build needs Durchblick 0.5.5 or a later 0.5
  (`find_package(xblick 0.5.5)`).

* **0.3.1** Two defaults change: the base name and the `source` label.

  The default base name is `cam/azurekinect`, no longer `robot/azurekinect`, so that the default fits any
  camera PC and follows the core's scheme `cam/<device>/<stream>`. All topics move with it (`cam/azurekinect/color`,
  `cam/azurekinect/depth`, ..., `cam/azurekinect/bodies`), and so do the camera node `/cam/azurekinect` with its
  parameters (a params file needs the key `/cam/azurekinect`) and the tracker's node `/cam/azurekinect/k4abt`. A
  script that subscribes to `robot/azurekinect/...` needs the new names, or the programs started with the old name:
  `xblick-azure-kinect --base robot/azurekinect` and `xblick-k4abt --base robot/azurekinect`. The tools
  `k4a_depth_to_color_check` and `k4a_depth_to_color_mirror` follow (`--base` default `cam/azurekinect`, the mirror's
  `--output` default `cam/azurekinect_sdk`).

  The default `source` label of the camera node in every frame's info record is `cam`, no longer `robot`, as in the
  core's `xblick cam` (with `--playback` it stays `recording`). A reader that filters on `source == "robot"` needs the
  new label, or the node started with `--source robot`. Both old values together:
  `xblick-azure-kinect --base robot/azurekinect --source robot`.

* **0.3.0** Builds against Durchblick 0.5, in which every name in code, on the wire and on disk is `xblick`. The
  programs take the same names; only the prose name of the project stays Durchblick. They work only with programs of
  Durchblick 0.5. Stream names, frame ids, options, parameters and the calibration record are unchanged. The TensorRT
  engine cache moved: the first start of `xblick-k4abt` builds the engine again (about 10 s), and the old directory
  can be deleted.

  | What | 0.2.0 | 0.3.0 |
  | --- | --- | --- |
  | Repository | `github.com/xblick/durchblick-azure-kinect` | `github.com/xblick/xblick-azure-kinect` |
  | Programs | `durchblick-azure-kinect`, `durchblick-azure-kinect-parameters`, `durchblick-k4abt` | `xblick-azure-kinect`, `xblick-azure-kinect-parameters`, `xblick-k4abt` |
  | CMake project | `durchblick_azure_kinect` | `xblick_azure_kinect` |
  | CMake package and targets | `durchblick_k4a`, `durchblick_k4a::durchblick_k4a`, `durchblick_k4a::durchblick_k4abt`, `durchblick_k4a::durchblick_k4a_egl` | `xblick_k4a`, `xblick_k4a::xblick_k4a`, `xblick_k4a::xblick_k4abt`, `xblick_k4a::xblick_k4a_egl` |
  | Package variables | `durchblick_k4a_CUDA`, `durchblick_k4a_BODY_TRACKING` | `xblick_k4a_CUDA`, `xblick_k4a_BODY_TRACKING` |
  | Installed files | `libdurchblick_k4a_egl.so`, `include/durchblick_k4a`, `lib/cmake/durchblick_k4a` | `libxblick_k4a_egl.so`, `include/xblick_k4a`, `lib/cmake/xblick_k4a` |
  | CMake options | `DURCHBLICK_K4A_CUDA`, `DURCHBLICK_K4A_BODY_TRACKING`, `DURCHBLICK_K4A_ONNXRUNTIME_DIR`, `DURCHBLICK_K4A_TENSORRT_DIR` | `XBLICK_K4A_CUDA`, `XBLICK_K4A_BODY_TRACKING`, `XBLICK_K4A_ONNXRUNTIME_DIR`, `XBLICK_K4A_TENSORRT_DIR` |
  | Compile definitions | `DURCHBLICK_K4A_CUDA`, `DURCHBLICK_K4A_ONNXRUNTIME_COMPAT` | `XBLICK_K4A_CUDA`, `XBLICK_K4A_ONNXRUNTIME_COMPAT` |
  | Exported function of the ONNX Runtime shim | `durchblick_onnxruntime_tensorrt_cache` | `xblick_onnxruntime_tensorrt_cache` |
  | TensorRT engine cache (default of `--tensorrt-cache`) | `$XDG_CACHE_HOME/durchblick-k4abt`, `~/.cache/durchblick-k4abt` | `$XDG_CACHE_HOME/xblick-k4abt`, `~/.cache/xblick-k4abt` |
  | Core package | `find_package(durchblick 0.4)`, `durchblick::durchblick`, `"durchblick/<header>.hpp"` | `find_package(xblick 0.5)`, `xblick::xblick`, `"xblick/<header>.hpp"` |
  | C++ namespace | `durchblick::k4a_node` | `xblick::k4a_node` |
  | Point cloud node in the tests | `durchblick-points` | `xblick-points` |
