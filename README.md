# Analog Devices 3D ToF SDK 

Please note, the [libaditof GitHub Wiki](https://github.com/analogdevicesinc/libaditof/wiki) is available with additional documentation.

## Release 7.1.0 Dependencies

```
ADTF Time-of-Flight Imager
├─ Single or Dual ADSD3500 v8.1.0
├─ ToF-drivers v7.0.0
└─ libaditof v7.1.0
   └─ Depth Compute Library 5.1.0
```

* Single or Dual ADSD3500 v8.1.0: for the library under SLA contact tof@analog.com
* ToF-driver v7.0.0: 
* libaditof v7.1.0: https://github.com/analogdevicesinc/libaditof/tree/rel-7.1.0 
* Depth Conpute LIbrary v5.1.0: for the library under SLA contact tof@analog.com

For reference, the latest Eval Kit, ADCAM 1.0.0, is available here: 

* Source Code: https://github.com/analogdevicesinc/ADCAM/tree/rel-1.0.0
* Releases: https://github.com/analogdevicesinc/ADCAM/releases

Note, the ADSD3500 Firmware and Depth Compute Libraries included with the evaluation kit are provided for evaluation only.

## Overview

The ADI ToF SDK is designed to support ADI's ToF hardware.

```
ToF Imager (ADSD3100 or ADSD3030)
            ||
            ||
    ADSD3500 (Dual or Single)
            ||
            || (MIPI for Frame Data)
            || (I2C or SPI for Control)
            ||
------------------------------------------
            |                      (Linux) 
       Host Driver
            |
            |
         libaditof


|| - Hardware Connection
 | - Software Connection
```

The SDK provides an API to control the ToF camera, AB, and depth frame streams.

License : [![License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Repos using libaditof:

* [ADTF3175D Eval Kit](https://github.com/analogdevicesinc/ToF)
* [ADCAM3175 Camera Kit](https://github.com/analogdevicesinc/ADCAM)

**Note, prior to committing to the repo it is important to format the source code, see the [code formatting](./doc/code-formatting.md).**

## Build libaditof SDK

Note: all code must be formatted by clang-format and issues via clang-tidy must be addressed.

See the documents:

* [code-formatting.md](doc/code-formatting.md)
* [code-style.md](doc/code-style.md)

### Linux Build

#### Pre-requisites
* CMake
* g++
* Python 3 - note, we are assuming Python 3.10 in this document, change as needed for your setup
* Doxygen - for documentation generation
* Graphviz - for documentation generation

#### Installing the pre-requisites

Note, *python3.10-dev* is specific to the NVIDIA Jetson Orin Nano Dev Kit Jetpack 6.2.

If your Linux does not use Python 3.10 you will need to change *python3.10-dev* to reflect the version of Linux on your system.

```console
sudo apt update
sudo apt install cmake g++ \
     doxygen graphviz \
     python3.10-dev
```

#### Dependencies

In addition the depth compute libraries are required. 

You can get the two library from the ADCAM release software, but please note in which case it is under an evaluation license.

For a non-eval license please contact us at *tof@analog.com*.

The two libraries files are:

* libtofi_compute.so
* libtofi_config.so

There are two options for pointing these libraries:

1. Set the **LIBTOFI_LIBDIR_PATH** enviroment variable to the path with these files.
2. Place the libraries must be in a folder called **libs** that in one level below the cloned ADCAM repo folder. For example:
```
(aditofpython_env) analog@analog-desktop:~/dev/ADCAM$ pwd
/home/analog/dev/ADCAM
(aditofpython_env) analog@analog-desktop:~/dev/ADCAM$ tree ../libs
../libs
├── libtofi_compute.so
└── libtofi_config.so
```

#### Lens scatter compensation

Lens scatter compensation runs on one of two backends, selected with `Camera::setLensScatterBackend()`. `LensScatterBackend::Auto` (default) uses CUDA on NVIDIA when available, else NEON; `Camera::getLensScatterBackends()` lists the ones available.

* **CUDA (GPU)**: its own build of the libraries, **libtofi_ls_compute.so** and **libtofi_ls_config.so**, placed in the same folder. Needs a usable CUDA GPU.
* **NEON (CPU)**: the ARM64 NEON build of **libtofi_compute.so** (ARM64-Rel5.3.0 or later). It loads the FFTW library **libfftw3f.so.3** at run time, so install it:
  ```
  sudo apt install libfftw3-single3
  ```
  or put the libfftw3f.so.3 shipped with the library in a folder listed in **LD_LIBRARY_PATH**; a copy only next to libtofi_compute.so is not found. Without FFTW, NEON lens scatter is not offered; standard depth and mode fusion still work.

## Building libaditof

### Linux Build
```
git clone https://github.com/analogdevicesinc/libaditof
cd libaditof
git checkout <branch or tag>
mkdir build && cd build
cmake -DNVIDIA=1 ..
cmake --build . --config RELEASE -j 6
```

SDK binary and associated softlinks are hare **build/libaditof.so* **

### Windows Build

See [windows-build.md](doc/windows-build.md).

## Camera Configuration File

### Saving the current configuration

Use `data_collect` with `--scf` to capture the live camera parameters to a JSON file:

```bash
./data_collect --m 0 --n 1 --scf /path/to/adcam_config.json
```

This saves all active depth parameters (JBLF, thresholds, FPS, etc.) for the given mode. Run once per mode and combine as needed.

The file has one entry per mode. Each mode holds `depth-compute` and `configuration-parameters`, plus one section per depth algorithm used with it, `mode-fusion` and/or `lens-scatter`:

```json
{
  "0": {
    "depth-compute": { "abThreshMin": 3.0, "confThresh": 25.0, ... },
    "configuration-parameters": { "fps": 30.0, ... },
    "mode-fusion": { "ABFusionEnabled": 1.0, ... }
  },
  "7": { ... }
}
```

The algorithm sections are used only while that algorithm runs (`Camera::setModeFusion()`, `Camera::setLensScatterCompensation()`); otherwise the mode's standard parameters apply.

### Loading the configuration

The SDK looks for `adcam_config.json` in the following order:

1. **Same directory as the executable** — place `adcam_config.json` next to your binary and it is picked up automatically.
2. **`ADCAM_CONFIG_PATH` environment variable** — set this to the full path of the config file to use it from any location:
   ```bash
   export ADCAM_CONFIG_PATH=/path/to/adcam_config.json
   ./your_app
   ```
   To make this permanent, add the `export` line to `~/.bashrc`. If the file is missing at runtime the SDK logs a warning and falls back to factory defaults automatically.
3. **Factory defaults** — if neither of the above is found, the SDK runs with built-in defaults.

The explicit path passed to `camera->initialize("/path/to/config.json")` always takes priority over auto-discovery.

## RGB Camera

With the RGB camera enabled (`rgbCameraEnable`, on by default), frames carry two extra data types, filled from the RGB frame paired with each depth frame:

* `rgb`: the RGB image as the depth camera sees it, B, G, R per depth pixel. Each depth pixel is mapped into the RGB image with the RGB-depth calibration (read from the chip) at a fixed 1 m; pixels outside the RGB field of view are 0.
* `xyz_color` (with `xyzEnable`): R, G, B, A per `xyz` point, projected with the point's own depth. A is the `XYZColorStatus`: `Valid`, `Occluded` (a nearer surface hides the point from the RGB camera; R, G, B are 0), `OutOfView`, `NoDepth` or `NoColor`. Points outside the RGB view are also zeroed in `xyz`.

`RGBDCoregistration` (`aditof/rgbd_coregistration.h`) does the same for data captured elsewhere.

For an RGB camera mounted upside down, `rgbRotate180` (default 0, in each mode's `configuration-parameters`) rotates the RGB image 180 degrees before it is used, so `rgb`, `xyz_color` and recordings carry the upright image. Set it in the JSON config or with `Camera::setRgbRotate180(true)` (Python: `camera.setRgbRotate180(True)`) after `initialize()`; it applies at the next `setMode()`.

`start()` streams no sooner than 3 s after the last ADSD3500 reset (the SDK resets the chip in `initialize()` and `stop()`), because frames streamed earlier can be corrupt.

## CMake Options

For the build options in [CMakeLists.txt](./CMakeLists.txt) see [cmake/readme.md](./cmake/readme.md).

## Tests

Test infrastructure using GoogleTests and PyTest has been added.

See [tests/README.md](./tests/README.md).
