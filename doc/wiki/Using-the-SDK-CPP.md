## Getting Started

### 1. Camera Discovery

At this stage the camera has not been discovered. Note, these is no need to manually reset the camera as the SDK does so if needed.

This example assumes that the first camera discovered will be used.

```
    System system;

    std::vector<std::shared_ptr<Camera>> cameras;
    status = system.getCameraList(cameras);
    if (status != Status::OK || cameras.empty()) {
        LOG(WARNING) << "No cameras found";
        return 0;
    }

    auto camera = cameras.front();
```

### 2. Setup callback

The callback is to intercept interrupts from the ADSD3500. Interrupts from the ADSD3500 report ADSD3500 interrupts but also the imager interrupts to the ADSD3500.

```
    // Registering a callback to be executed when ADSD3500 issues an interrupt
    std::shared_ptr<DepthSensorInterface> sensor = camera->getSensor();
    aditof::SensorInterruptCallback callback = [](Adsd3500Status status) {
        LOG(INFO) << "Running the callback for which the status of ADSD3500 "
                     "has been "
                     "forwarded. ADSD3500 status = "
                  << status;
    };
    Status registerCbStatus =
        sensor->adsd3500_register_interrupt_callback(callback);
    if (status != Status::OK) {
        LOG(WARNING) << "Could not register callback";
    }
```

### 3. Initialize Camera

The next stage is to initialize the camera. The user can provide a configuration JSON file to initialize the system: SDK and ADSD3500. The configuration JSON file is covered in the Wiki.

```
    if (!configFile.empty()) {
        status = camera->initialize(configFile);
    } else {
        status = camera->initialize();
    }

    if (status != Status::OK) {
        LOG(ERROR) << "Could not initialize camera!";
        return 0;
    }
```

### 4. Setup Camera for use

At this point the user is ready to finalize configuration before starting streaming.

* getDetails is used to retrieved information about the camera. You can see the CameraDetails structure [here](https://github.com/analogdevicesinc/libaditof/blob/91b46285bc4cc4ecfde6df3f890c1a468ae39aff/sdk/include/aditof/camera_definitions.h#L124).
* getAvailableModes is used to get the list of modes supported by the device.
  * Where for example for ADCAM Crosby mode 0 is short range mega-pixel, mode 1 is long range mega-pixel, mode 2 is short range quarter mega-pixel and mode 3 is long range quarter mega-pixel. Additional modes may be available and modes differ depending on the module type.
* setMode is used to selected a mode to use.
  * Only after set mode should additional tailoring such [setFrameRate](https://github.com/analogdevicesinc/libaditof/blob/91b46285bc4cc4ecfde6df3f890c1a468ae39aff/sdk/src/cameras/itof-camera/camera_itof.cpp#L3298) should be used.

```
    aditof::CameraDetails cameraDetails;
    camera->getDetails(cameraDetails);

    std::vector<uint8_t> availableModes;
    camera->getAvailableModes(availableModes);
    if (availableModes.empty()) {
        std::cout << "no mode available!";
        return 0;
    }

    status = camera->setMode(mode);
    if (status != Status::OK) {
        LOG(ERROR) << "Could not set camera mode!";
        return 0;
    }
```

### 5. Enter Frame Receive Loop

To receive frames:
1. Start the camera.
2. Request frames.
   * At this point do not send command to the camera. It may interrupt frame reception. Instead rely on the callback to indicate problems upstream.
   * Frames are being brought into the SDK independently of the _requestFrame_ call. __requestFrame__ pulls processed frames for internal SDK FIFOs.
3. Stop the camera.

```
    status = camera->start();

    aditof::Frame frame;

    status = camera->requestFrame(&frame);
    if (status != Status::OK) {
        LOG(ERROR) << "Could not request frame!";
        return 0;
    } else {
        LOG(INFO) << "Successfully requested frame!";
    }

    # See the section ****Getting Data from a Frame Class Instance**** on how to extract data from the frame instance.

    status = camera->stop();
    if (status != Status::OK) {
        LOG(ERROR) << "Could not stop the camera!";
        return 0;
    }

```

## Getting Data from a Frame Class Instance

```
    # This assumes _frame_ was populated from the requestFrame operation.

    # Get the meta data for the Frame class instance: frame
    Metadata metadata;
    status = frame.getMetadataStruct(metadata);
    if (status != Status::OK) {
        LOG(ERROR) << "Could not get frame metadata!";
        return 0;
    }

    # The frame type desired - note this are already retrieved waiting to be pulled from the Frame class instance: frame
    std::string frameType = "ab"; //ab, depth, xyz

    if (frame.haveDataType(frameType)) {

        # Get metadata for a specific frame type
        FrameDataDetails fDetails;
        frame.getDataDetails(frameType, fDetails);

        # Get the frame type specific data from the Frame class instance: frame. This is the actual data.
        # 'data1' is not allocated here, see below for details on the frame type.
        Status status = Status::OK;
        status = frame.getData(frameType, &data1);
        if (status != Status::OK) {
            LOG(ERROR) << "Could not get frame data " + frameType + "!";
            return status;
        }
    }
```
* Structures used above:
  * [struct Metadata](https://github.com/analogdevicesinc/libaditof/blob/91b46285bc4cc4ecfde6df3f890c1a468ae39aff/sdk/include/aditof/frame_definitions.h#L140)
  * [struct FrameDetails](https://github.com/analogdevicesinc/libaditof/blob/91b46285bc4cc4ecfde6df3f890c1a468ae39aff/sdk/include/aditof/frame_definitions.h#L86)
* _getData_ data types sizes in bytes:
  * "ab": width * height * sizeof(uint16_t)
  * "depth": width * height * sizeof(uint16_t)
  * "xyz": width * height * sizeof(uint16_t) * 3

## Recording and Playback of Frames

The SDK has a native method for record and playback of recorded frames.

Frames are save early in the SDK, in [_connections_](https://github.com/analogdevicesinc/libaditof/tree/main/sdk/src/connections) layer of the SDK.

[_connections/target_](https://github.com/analogdevicesinc/libaditof/tree/main/sdk/src/connections/target) saves frames via [_bufferprocessor.cpp_](https://github.com/analogdevicesinc/libaditof/blob/main/sdk/src/connections/target/buffer_processor.cpp).

And playback is done via [_connections/offline](https://github.com/analogdevicesinc/libaditof/tree/main/sdk/src/connections/offline).

Saving frames is done after processing by the depth compute algorithm.

Typical frame sizes per recording for the Dual ADSD3500 case with the megapixel imager, where metadata, depth and AB frames are stored.

| |QVGA|VGA|QMP|MP|Notes|
|-|----|---|---|--|--|
|Image Width|320 pixels|640 pixels|512 pixels|1,024 pixels||
|Image Height|256 pixels|512 pixels|512 pixels|1,024 pixels||
|***|***|***|***|***|***|
|# Frames|1|1|1|1||
|File Header|672 bytes|672 bytes|672 bytes|672 bytes||
|Frame Marker|4 bytes|4 bytes|4 bytes|4 bytes||
|Buffer Size|4 bytes|4 bytes|4 bytes|4 bytes||
|AB|163,840 bytes|655,360 bytes|524,288 bytes|2,097,152 bytes||
|Depth|163,840 bytes|655,360 bytes|524,288 bytes|2,097,152 bytes||
|Confidence|327,680 bytes|1,048,576 bytes|||MegaPixel mode does not currently have confidence frames with Dual ADSD3500|
|Metadata|0 bytes|0 bytes|0 bytes|0 bytes|Metadata is the first 128 bytes of the AB frame.|
||656,040 bytes|1,311,400 bytes|2,097,832 bytes|4,194,984 bytes||


### Recording Frames

```
    status = camera->start();
    // Check the camera status

    status = camera->startRecording(<PATH TO SAVE RECORDING ON SSD>);
    // Check the camera status

    // Start getting frames to the host via requestFrame until ready to stop.

    status = camera->stopRecording();
    // Check the camera status

    status = camera->stop();
    // Check the camera status
```

## Depth Algorithms

Besides standard depth compute, the SDK can run two optional depth algorithms on the host:

| Algorithm | `DepthAlgorithm` | What it does | Input |
|---|---|---|---|
| [Mode Fusion](#mode-fusion) | `ModeFusion` | Fuses frames of one or two modes into one depth frame: extended depth range, invalidation of unreliable pixels (multipath), rejection of inconsistent measurements (flying pixels) | ADSD3500 ISP output |
| [Lens Scatter Compensation](#lens-scatter-compensation) | `LensScatter` | Removes lens scatter (stray light) from depth | raw sensor frames (ISP bypassed) |

The two are **mutually exclusive**: `setModeFusion()` turns lens scatter off, and enabling lens scatter ends mode fusion at the next `setMode()`. Both work only with the camera connected to the host running the SDK: not over the network and not in playback.

The depth compute libraries are loaded at run time from the libraries folder (e.g. `../libs/`), or from the folders set in `ADITOF_TOFI_LIBDIR` (`libtofi_compute.so`, `libtofi_config.so`) and `ADITOF_TOFI_LENS_SCATTER_LIBDIR` (`libtofi_ls_compute.so`, `libtofi_ls_config.so`). Check what they support after `initialize()`:

```
    std::vector<aditof::DepthAlgorithm> algorithms;
    status = camera->getSupportedDepthAlgorithms(algorithms); // None, ModeFusion, LensScatter
```

If only the CUDA lens scatter libraries are installed, the camera supports `LensScatter` only, and `initialize()` enables it.

Each algorithm has its own parameters per mode, kept apart from the standard depth parameters. Read them with `getDepthAlgorithmParams(algorithm, mode, params)`; change them with `setFrameProcessParams()` or in the JSON config file, in the mode's `"mode-fusion"` or `"lens-scatter"` section. They are used only while the algorithm runs.

## Mode Fusion

### Short Range and Long Range modes

Mode fusion pairs Short Range (SR) and Long Range (LR) modes; `aditof::isShortRangeMode()` and `aditof::isLongRangeMode()` tell them apart:

* ADTF3066: SR modes 0, 1, 3, 6; LR modes 7, 8.
* Other imagers: 2 frequencies is SR, 3 or more is LR.

PCM modes cannot be fused.

### Methods

| `ModeFusionMethod` | Frames In | Output rate | Purpose |
|---|---|---|---|
| `SrLr` | 1 Short Range + 1 Long Range | Sensor FPS / 2 | Extend usable depth range by combining the complementary strengths of SR and LR measurements |
| `LrInvalidation` | 1 frame (SR or LR) | Sensor FPS | Identify and invalidate unreliable depth pixels, including those affected by multipath interference |
| `TwoLrFrames` | 2 LR frames (same or different configurations) | Sensor FPS / 2 | Improve depth reliability by identifying and rejecting inconsistent measurements, including flying pixels |

The two modes of `SrLr` and `TwoLrFrames` must have the same resolution, e.g. 0 and 7 for `SrLr`, 7 and 7 for `TwoLrFrames`.

`getModeFusionPartners(method, mode, partners)` lists the valid second modes for a first mode, with their names (e.g. `"512x640 Long Range"`). An invalid pair makes `setModeFusion()` return `Status::INVALID_ARGUMENT` and log the valid partners.

### Starting mode fusion

Call `setModeFusion()` **instead of** `setMode()`. It sets up the modes, Dynamic Mode Switching and metadata in AB itself; no JSON config is needed.

```
    aditof::ModeFusionConfig fusion;
    fusion.method = aditof::ModeFusionMethod::SrLr;
    fusion.firstMode = 0;  // SR
    fusion.secondMode = 7; // LR, same resolution

    status = camera->setModeFusion(fusion);
    if (status != Status::OK) {
        LOG(ERROR) << "Could not start mode fusion!";
        return 0;
    }

    status = camera->start();
    status = camera->requestFrame(&frame); // fused depth, ab, conf, ...
    status = camera->stop();
```

For `LrInvalidation`, set only `firstMode`, and choose the criterion with `lrInvalType` before `setModeFusion()`:

```
    fusion.method = aditof::ModeFusionMethod::LrInvalidation;
    fusion.firstMode = 7;
    std::map<std::string, std::string> params = {{"lrInvalType", "1"}};
    camera->setFrameProcessParams(params, fusion.firstMode);
    status = camera->setModeFusion(fusion);
```

* Fusion ends with the next `setMode()` call.
* After `stop()`, call `setModeFusion()` again before `start()`.
* `adsd3500SetFrameRate()` may be called after `setModeFusion()` to set the sensor frame rate.
* `getModeFusion()` reports the active fusion (`ModeFusionMethod::None` when inactive). In playback it reports the fusion the recording was made with.

### Mode fusion parameters

These are the `DepthAlgorithm::ModeFusion` params, set per mode in the `"mode-fusion"` section of the JSON config or with `setFrameProcessParams()`. Each one only affects the method it belongs to. On/off parameters take 0 (off) or 1 (on).

**`SrLr`**

| Parameter | Default | Meaning |
|---|---|---|
| `ABFusionEnabled` | 0 (off) | When on, the AB (active brightness) images of the SR and LR frames are fused as well as the depth. |

**`LrInvalidation`**

| Parameter | Default | Meaning |
|---|---|---|
| `lrInvalType` | 1 | What decides whether a pixel is invalidated: 1 = AB, 2 = edge confidence, 3 = confidence, 4 = radial depth. |
| `lrInvalThreshold` | 150 | Cut-off value used with `lrInvalType` 1, 2 and 3. Pixels that fail it are invalidated. |
| `lrInvalRadialMin` | 100 | Lower end of the valid radial depth range, in mm, used with `lrInvalType` 4. Must be below `lrInvalRadialMax`. |
| `lrInvalRadialMax` | 7500 | Upper end of the valid radial depth range, in mm, used with `lrInvalType` 4. |
| `edgeConfidenceEnabled` | 0 (off) | Turns on the ADSD3500 edge-confidence output. Must be on for `lrInvalType` 2 and 3. |

**`TwoLrFrames`**

| Parameter | Default | Meaning |
|---|---|---|
| `twoLRFramesThreshold` | 100 | Largest depth difference allowed between the two frames for a pixel. Pixels that differ by more are rejected. |
| `frameAOutputEnabled` | 0 (off) | When on, frame A (the `firstMode` frame) is output. |

`modeFusionEnabled`, `srlrFusionEnabled`, `lrInvalEnabled`, `twoLRFramesFusionEnabled` and `IsSRFrameFirst` are set by `setModeFusion()` from the method and modes; values in the JSON config are overridden.

```json
{
  "0": {
    "depth-compute": { ... },
    "configuration-parameters": { ... },
    "mode-fusion": { "ABFusionEnabled": 1.0 }
  }
}
```

## Lens Scatter Compensation

### Requirements

Lens scatter compensation runs on the CPU (NEON) or the GPU (CUDA):

| Backend | Needs |
|---|---|
| NEON (CPU) | ARM64 NEON build of `libtofi_compute.so` (ARM64-Rel5.3.0 or later) and FFTW, `libfftw3f.so.3`: `sudo apt install libfftw3-single3`, or put the shipped copy in a folder listed in `LD_LIBRARY_PATH` (a copy only next to `libtofi_compute.so` is not found) |
| CUDA (GPU) | `libtofi_ls_compute.so` and `libtofi_ls_config.so`, and a usable CUDA GPU |

PCM modes have no lens scatter compensation.

### Enabling lens scatter compensation

Enable it, then call `setMode()` with a non-PCM mode. The ADSD3500 then outputs raw frames (ISP bypassed) and depth is computed on the host with lens scatter compensation; the CCB is read from the module for this.

```
    status = camera->setLensScatterCompensation(true); // applied at the next setMode()
    status = camera->setMode(0);
    status = camera->start();
    status = camera->requestFrame(&frame);
    status = camera->stop();
```

`setLensScatterCompensation(false)` followed by `setMode()` returns to standard depth.

### Selecting the backend

Select the backend before `setMode()`:

```
    std::vector<aditof::LensScatterBackend> backends;
    camera->getLensScatterBackends(backends);                     // Neon, Cuda
    camera->setLensScatterBackend(aditof::LensScatterBackend::Auto);
    camera->setLensScatterCompensation(true);
    camera->setMode(0);

    aditof::LensScatterBackend used;
    camera->getLensScatterBackend(used);                          // resolved backend
```

* `Auto` (default): CUDA on NVIDIA when its libraries load and a GPU is usable, else NEON. It also falls back to NEON when CUDA lens scatter fails to initialize.
* `Neon`: CPU, in the standard depth compute library.
* `Cuda`: GPU, in the lens scatter libraries.

### Lens scatter parameters

Each mode's `DepthAlgorithm::LensScatter` params (`"lens-scatter"` section of the JSON config) are added to its standard depth params while lens scatter is enabled. The defaults are tuned for the module and normally need no change.

## Examples

| Example | Mode Fusion | Lens Scatter |
|---|---|---|
| `first-frame` (C++) and `first_frame.py` | `--fuse 0,7 --fusion-method srlr`<br>`--fuse 7 --fusion-method lrinval --lrinval-type 1`<br>`--fuse 7,7 --fusion-method twolr` | `--m 0 --lens-scatter` |
| `data_collect` | same `--fuse` options as first-frame | `--m 0 --lens-scatter` |
| `tof-viewer` | **Depth Feature**: *Mode Fusion*, then **Fusion Method** (*SR/LR*, *LR Invalidation*, *Two LR Frames*) and **Second Mode** or **LR Invalidation Type** | **Depth Feature**: *Lens Scatter* |
| `depth-image-animation-pygame.py` | depth feature, fusion method and mode dropdowns | *Lens Scatter* depth feature |

`--fuse` overrides `--m`; neither `--fuse` nor `--lens-scatter` works with `--ip`.
```