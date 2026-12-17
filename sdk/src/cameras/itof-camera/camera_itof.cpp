/*
 * MIT License
 *
 * Copyright (c) 2025 Analog Devices, Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#include "camera_itof.h"
#include "aditof/frame.h"
#include "aditof/frame_operations.h"
#include "connections/target/config/sensor-tables/device_parameters.h"
#include "hardware/adsd3500_registers.h"
#include "helpers/depth_compute_library.h"
#include "helpers/depth_parameter_mapper.h"
#include "utils_ini.h"

#ifdef ADITOF_ON_TARGET
#include "connections/target/adsd3500/adsd3500_sensor.h" // For Adsd3500Sensor cast + BufferProcessor (transitively)
#endif
#ifdef HAS_RGB_CAMERA
#include <aditof/ar0234_sensor.h> // For RGBSensor/RGBFrame
#endif

#include "../../platform/platform_impl.h"
#include "aditof/adsd3500_hardware_interface.h"
#include "aditof/playback_interface.h"
#include "aditof/recordable_interface.h"
#include "aditof/utils.h"
#include "crc.h"
#include "tofi/algorithms.h"
#include "tofi/floatTolin.h"
#include "tofi/tofi_config.h"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <json.h>
#include <limits.h>
#include <sstream>
#include <unistd.h>

#include <aditof/log.h>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <list>
#include <math.h>
#include <string>
#include <thread>
#include <vector>

#undef NDEBUG
#include <cassert>

using aditof::RecordingManager;

// TEMPORARY: RGB intrinsics + rgb2tof extrinsics from a file instead of the
// chip NVM, for modules whose NVM cannot be written yet (GMSL3). The file is
// the 104-byte blob written by rgbd_nvm_tools/rgbd_json_to_bin.py.
static const char *rgbdCalibrationFileOverride() {
    const char *path = std::getenv("ADITOF_RGBD_CALIBRATION_FILE");
    return (path && *path) ? path : nullptr;
}

// Logs both fusion modes' ini parameters in the same format setMode() uses.
static void logFusionParams(
    int firstMode, const std::map<std::string, std::string> &firstParams,
    int secondMode, const std::map<std::string, std::string> &secondParams) {
    LOG(INFO) << "Using the following configuration parameters for mode "
                 "fusion "
              << firstMode << " + " << secondMode;
    for (const auto &entry : {std::make_pair(firstMode, &firstParams),
                              std::make_pair(secondMode, &secondParams)}) {
        LOG(INFO) << "";
        LOG(INFO) << "Mode " << entry.first << ":";
        for (const auto &param : *entry.second) {
            LOG(INFO) << param.first << " : " << param.second;
        }
    }
}

static const char *fusionMethodName(aditof::ModeFusionMethod method) {
    switch (method) {
    case aditof::ModeFusionMethod::SrLr:
        return "SR/LR fusion";
    case aditof::ModeFusionMethod::LrInvalidation:
        return "LR invalidation fusion";
    case aditof::ModeFusionMethod::TwoLrFrames:
        return "two-LR-frames fusion";
    default:
        return "none";
    }
}

static const char *lensScatterBackendName(aditof::LensScatterBackend backend) {
    switch (backend) {
    case aditof::LensScatterBackend::Neon:
        return "NEON (CPU)";
    case aditof::LensScatterBackend::Cuda:
        return "CUDA (GPU)";
    default:
        return "Auto";
    }
}

/**
 * @brief Rotates XYZ lookup tables 90° for portrait VGA orientation.
 *
 * Performs a 90° clockwise (default) or counter-clockwise rotation of the
 * X, Y, Z coefficient tables used for 3D pointcloud generation. Also rotates
 * the 3D coordinate system to keep world-space alignment after rotation:
 * (x, y, z) → (-y, x, z) for clockwise, (y, -x, z) for counter-clockwise.
 *
 * This operation is required when the imager is mounted in portrait orientation
 * (e.g., ADTF3066 in VGA mode) but pointcloud output should match landscape
 * sensor calibration.
 *
 * Uses cache-blocking optimization (64×64 tiles) and fused plane processing to
 * maximize L1 cache efficiency, similar to buffer_processor frame rotation.
 *
 * @param[in,out] p_x_table Pointer to X coefficient table
 * @param[in,out] p_y_table Pointer to Y coefficient table
 * @param[in,out] p_z_table Pointer to Z coefficient table
 * @param[in] width Original frame width (number of columns before rotation)
 * @param[in] height Original frame height (number of rows before rotation)
 * @param[in] ccw Rotate counter-clockwise instead of clockwise
 */
void rotateXYZTables(const float **p_x_table, const float **p_y_table,
                     const float **p_z_table, uint32_t width, uint32_t height,
                     bool ccw) {
    if (!p_x_table || !p_y_table || !p_z_table || !*p_x_table || !*p_y_table ||
        !*p_z_table) {
        return;
    }

    // Allocate rotated tables
    float *x_rot = (float *)calloc(width * height, sizeof(float));
    float *y_rot = (float *)calloc(width * height, sizeof(float));
    float *z_rot = (float *)calloc(width * height, sizeof(float));

    if (!x_rot || !y_rot || !z_rot) {
        free(x_rot);
        free(y_rot);
        free(z_rot);
        return;
    }

    // Cache-blocking: Process all 3 planes (X, Y, Z) together in one pass
    // blkX 16KB + blkY 16KB + blkZ 16KB = 48KB < L1D 64KB → stays in cache
    constexpr uint32_t T = 64;
    const float *__restrict__ src_x = *p_x_table;
    const float *__restrict__ src_y = *p_y_table;
    const float *__restrict__ src_z = *p_z_table;
    float *__restrict__ dst_x = x_rot;
    float *__restrict__ dst_y = y_rot;
    float *__restrict__ dst_z = z_rot;

    // Process in 64×64 tiles for cache efficiency
    // Rotate 90° CW: original(r,c) -> rotated(c, H-1-r)
    // Also rotate 3D coordinates: (x,y,z) -> (-y,x,z)
    float blkX[T][T], blkY[T][T], blkZ[T][T];

    for (uint32_t r0 = 0; r0 < height; r0 += T) {
        for (uint32_t c0 = 0; c0 < width; c0 += T) {
            // Load tile from all 3 planes
            uint32_t rEnd = (r0 + T < height) ? T : (height - r0);
            uint32_t cEnd = (c0 + T < width) ? T : (width - c0);

            for (uint32_t r = 0; r < rEnd; ++r) {
                uint32_t srcRow = r0 + r;
                for (uint32_t c = 0; c < cEnd; ++c) {
                    uint32_t srcIdx = srcRow * width + (c0 + c);
                    blkX[r][c] = src_x[srcIdx];
                    blkY[r][c] = src_y[srcIdx];
                    blkZ[r][c] = src_z[srcIdx];
                }
            }

            // Rotate tile and apply coordinate transform
            for (uint32_t r = 0; r < rEnd; ++r) {
                uint32_t srcRow = r0 + r;
                for (uint32_t c = 0; c < cEnd; ++c) {
                    uint32_t srcCol = c0 + c;
                    if (ccw) {
                        // 90° CCW: (r,c) -> (W-1-c, r); (x,y,z) -> (y,-x,z)
                        uint32_t dstIdx =
                            ((width - 1) - srcCol) * height + srcRow;
                        dst_x[dstIdx] = blkY[r][c];
                        dst_y[dstIdx] = -blkX[r][c];
                        dst_z[dstIdx] = blkZ[r][c];
                    } else {
                        // 90° CW: (r,c) -> (c, H-1-r); (x,y,z) -> (-y,x,z)
                        uint32_t dstIdx =
                            srcCol * height + ((height - 1) - srcRow);
                        dst_x[dstIdx] = -blkY[r][c];
                        dst_y[dstIdx] = blkX[r][c];
                        dst_z[dstIdx] = blkZ[r][c];
                    }
                }
            }
        }
    }

    // Replace original tables
    free((void *)*p_x_table);
    free((void *)*p_y_table);
    free((void *)*p_z_table);
    *p_x_table = x_rot;
    *p_y_table = y_rot;
    *p_z_table = z_rot;
}

/**
 * @brief Constructor for CameraItof.
 *
 * Initializes a camera instance with a depth sensor interface and version information.
 * Sets up default camera parameters, XYZ table pointers, and determines sensor type
 * (ADSD3500, offline, etc.). Detects imager type from sensor name.
 *
 * @param[in] depthSensor Shared pointer to DepthSensorInterface for V4L2 communication.
 * @param[in] ubootVersion U-Boot bootloader version string.
 * @param[in] kernelVersion Linux kernel version string.
 * @param[in] sdCardImageVersion SD card image/firmware version string.
 * @param[in] netLinkTest Optional network link test flag.
 *
 * @note Calls FloatToLinGenerateTable() and checks sensor name to determine
 *       if ADSD3500 or offline mode should be used.
 */
CameraItof::CameraItof(
    std::shared_ptr<aditof::DepthSensorInterface> depthSensor,
    const std::string &ubootVersion, const std::string &kernelVersion,
    const std::string &sdCardImageVersion, const std::string &netLinkTest)
    : m_config(std::make_unique<aditof::CameraConfiguration>()),
      m_calibrationMgr(
          std::make_unique<aditof::CalibrationManager>(depthSensor)),
      m_adsd3500Ctrl(std::make_unique<aditof::Adsd3500Controller>(depthSensor)),
      m_recordingMgr(std::make_unique<aditof::RecordingManager>(
          depthSensor, m_calibrationMgr.get(), m_config.get())),
      m_sensorConfigHelper(std::make_unique<aditof::SensorConfigHelper>(
          depthSensor, m_config.get())),
      m_initManager(std::make_unique<aditof::CameraInitializationManager>(
          depthSensor, m_calibrationMgr.get(), m_adsd3500Ctrl.get(),
          m_config.get())),
      m_frameAcqManager(std::make_unique<aditof::CameraFrameAcquisitionManager>(
          depthSensor, m_calibrationMgr.get(), m_config.get())),
      m_rgbdFusion(std::make_unique<aditof::RgbdFusionManager>()),
      m_depthSensor(depthSensor), m_adsd3500Hardware(nullptr),
      m_devStarted(false), m_devStreaming(false), m_adsd3500Enabled(false),
      m_isOffline(false), m_xyzEnabled(true), m_xyzSetViaApi(false),
      m_rgbEnabled(false), m_cameraFps(0), m_modesVersion(0),
      m_imagerType(aditof::ImagerType::UNSET) {

#ifdef HAS_RGB_CAMERA
    m_rgbStatus.detected = false;
    m_rgbStatus.enabled = false;
    m_rgbStatus.path = "";
    m_rgbStatus.openStatus = aditof::Status::UNAVAILABLE;
#endif

    m_adsd3500Hardware =
        std::dynamic_pointer_cast<aditof::Adsd3500HardwareInterface>(
            depthSensor);

    if (!m_adsd3500Hardware) {
        LOG(WARNING) << "ADSD3500 hardware interface not available (playback "
                        "mode or unsupported sensor)";
    }

    // Initialize DepthParameterMapper after camera is constructed (avoids circular dependency)
    m_depthParamMapper = std::make_unique<aditof::DepthParameterMapper>(this);

    FloatToLinGenerateTable();
    m_details.mode = -1;
    m_details.uBootVersion = ubootVersion;
    m_details.kernelVersion = kernelVersion;
    m_details.sdCardImageVersion = sdCardImageVersion;
    m_netLinkTest = netLinkTest;
    m_isOffline = false;

    if (!depthSensor) {
        LOG(WARNING) << "Invalid instance of a depth sensor";
        return;
    }

    aditof::SensorDetails sDetails;
    m_depthSensor->getDetails(sDetails);
    m_details.cameraId = sDetails.id;
    m_details.connection = sDetails.connectionType;

    std::string sensorName;
    m_depthSensor->getName(sensorName);
    LOG(INFO) << "Sensor name = " << sensorName;
    if (sensorName == "adsd3500") {
        m_adsd3500Enabled = true;
        m_isOffline = false;
    } else if (sensorName == "offline") {
        m_adsd3500Enabled = false;
        m_isOffline = true;
    }

    m_adsd3500_master = true;
}

/**
 * @brief Destructor for CameraItof.
 *
 * Cleans up resources (XYZ tables, etc.) when camera object is destroyed.
 * Calibration manager cleanup is automatic via unique_ptr.
 */
CameraItof::~CameraItof() {
    // Cleanup is handled automatically by CalibrationManager destructor
}

/**
 * @brief Initializes the camera and sets up depth computation parameters.
 *
 * In offline mode, prepares for playback from a recorded file. In online mode,
 * opens the V4L2 sensor interface, detects imager type, reads intrinsic and
 * dealias parameters from ADSD3500, retrieves available modes and their details,
 * loads or generates depth processing parameters, and configures MIPI, deskew,
 * temperature compensation, and edge confidence settings.\n
 * Also reads serial number if supported by firmware.
 *
 * @param[in] configFilepath Path to a JSON configuration file with depth parameters.
 *                            If empty, uses firmware defaults.\n
 *
 * @return aditof::Status::OK on successful initialization;\n
 *         aditof::Status::UNAVAILABLE if online mode is misconfigured;\n
 *         error codes if sensor operations fail (open, control, parameter reads).\n
 *
 * @note This function is called automatically during camera setup before streaming.\n
 *       In online mode, requires a valid depthSensor interface.\n
 *       Creates and caches intrinsic parameters and dealias data for each mode.\n
 */
aditof::Status CameraItof::initialize(const std::string &configFilepath) {
    using namespace aditof;
    Status status = Status::OK;

    if (m_isOffline) {
        status = m_initManager->initializeOfflineMode();
        return status;
    }

    if (!m_adsd3500Enabled) {
        LOG(ERROR) << "This usecase is no longer supported.";
        return Status::UNAVAILABLE;
    }

#ifdef HAS_RGB_CAMERA
    if (!m_rgbStatus.detected || m_rgbStatus.path.empty()) {
        LOG(ERROR) << "RGB camera not found";
        return Status::UNAVAILABLE;
    }
    if (m_rgbStatus.openStatus != Status::OK) {
        LOG(ERROR) << "Failed to open RGB camera at " << m_rgbStatus.path;
        return m_rgbStatus.openStatus;
    }
#endif

    if (!m_netLinkTest.empty()) {
        m_depthSensor->setControl("netlinktest", "1");
    }

    std::string effectiveConfigPath;
    status = m_initManager->initializeOnlineMode(
        m_details, m_availableModes, m_availableSensorModeDetails, m_imagerType,
        m_adsd3500FwGitHash, configFilepath, effectiveConfigPath);

    // Store the effective config path (auto-discovered or provided)
    m_initConfigFilePath = effectiveConfigPath;

    if (status != Status::OK) {
        return status;
    }

    m_devStarted = true;

    // Load depth process parameters from config or firmware
    status = retrieveDepthProcessParams();
    if (status != Status::OK) {
        LOG(ERROR) << "Failed to load process parameters!";
        return status;
    }

    // Needs the depth parameters to know which modes compute depth without ISP.
    if (m_initManager->loadCCBDataIfNeeded(m_availableModes) != Status::OK) {
        LOG(WARNING) << "CCB loading had issues, continuing initialization";
    }

    // TEMPORARY (two depth compute libraries): the lens scatter-only build
    // has no standard depth. Remove once one library has every algorithm.
    if (!isDepthAlgorithmSupported(DepthAlgorithm::None) &&
        isDepthAlgorithmSupported(DepthAlgorithm::LensScatter)) {
        LOG(INFO) << "The depth compute library only runs lens scatter "
                     "compensation; enabling it";
        status = setLensScatterCompensation(true);
        if (status != Status::OK) {
            return status;
        }
    }

    return Status::OK;
}

/**
 * @brief Starts the camera and begins frame streaming.
 *
 * Initiates the underlying depth sensor to start capturing and streaming
 * depth frames. Sets the internal streaming flag to indicate the camera is active.
 *
 * @return aditof::Status::OK on successful start;
 *         error codes from depth sensor if start operation fails.
 */
aditof::Status CameraItof::start() {
    using namespace aditof;

    // Read before STREAMON: the chip read drops frames once streaming, and
    // recordings carry the calibration. Skipped where the module has none
    // (GMSL3): the failed read leaves the chip in burst mode.
    m_rgbdFusion->reset();
    const bool readChipCalibration =
        m_rgbEnabled &&
        (aditof::platform::Platform::getInstance().hasChipRgbdCalibration() ||
         rgbdCalibrationFileOverride());
    if (readChipCalibration || m_isOffline) {
        uint8_t calibration[RecordingManager::RGBD_CALIBRATION_SIZE] = {};
        if (readRGBDCalibrationFromChip(calibration) == Status::OK) {
            m_rgbdFusion->loadCalibration(calibration, sizeof(calibration));
        }
    }

#ifdef HAS_RGB_CAMERA
    m_rgbSync = RgbSyncStats();

    // The RGB sensor is triggered by the depth stream, so it has to be armed
    // first; its start() returns once it waits for triggers.
    const bool useRgb = m_rgbOutputs && m_rgbSensor;
    BufferProcessor *rgbBufProc = nullptr;
    if (useRgb) {
        Status rgbStatus = m_rgbSensor->start();
        if (rgbStatus != Status::OK) {
            LOG(ERROR) << "Failed to start RGB sensor";
            return rgbStatus;
        }
        auto adsd3500Sensor =
            std::dynamic_pointer_cast<Adsd3500Sensor>(m_depthSensor);
        if (adsd3500Sensor) {
            rgbBufProc = dynamic_cast<BufferProcessor *>(
                adsd3500Sensor->getBufferProcessor());
        }
        if (rgbBufProc) {
            // The backend returns with its frame queue empty, so every RGB
            // frame from here on is triggered by the depth stream.
            rgbBufProc->setRGBSensor(m_rgbSensor.get());
            rgbBufProc->enableRGBCapture(true);
            LOG(INFO) << "RGB sensor started before depth";
        }
    }
#endif

    // Start depth sensor (V4L2 STREAMON)
    Status status = m_depthSensor->start();
    if (Status::OK != status) {
        LOG(ERROR) << "Error starting adsd3500.";
#ifdef HAS_RGB_CAMERA
        if (useRgb && m_rgbSensor->isCapturing()) {
            if (rgbBufProc) {
                rgbBufProc->enableRGBCapture(false);
            }
            m_rgbSensor->stop();
        }
#endif
        return status;
    }
    m_devStreaming = true;
#ifdef HAS_RGB_CAMERA
    // The depth start can wait for the chip to settle; count from the stream.
    m_rgbSync.started = std::chrono::steady_clock::now();
#endif

    return aditof::Status::OK;
}

/**
 * @brief Stops the camera and halts frame streaming.
 *
 * Terminates frame capture from the underlying depth sensor. In offline mode,
 * stops playback of recorded frames. Clears the streaming flag to indicate
 * the camera is no longer active.
 *
 * @return aditof::Status::OK on successful stop;
 *         status from depth sensor operations if issues occur during shutdown.
 */
aditof::Status CameraItof::stop() {
    aditof::Status status = aditof::Status::OK;

    // Only attempt to stop playback if start() actually opened it; otherwise
    // the file stream was never open and stopPlayback() would just log a
    // spurious error (e.g. when closing/reopening a file before streaming).
    if (m_isOffline && m_devStreaming) {
        auto playbackInterface =
            std::dynamic_pointer_cast<aditof::PlaybackInterface>(m_depthSensor);
        if (playbackInterface) {
            status = playbackInterface->stopPlayback();
            if (status != aditof::Status::OK) {
                LOG(INFO) << "Failed to stop playback of offline file!";
            }
        }
    }

#ifdef HAS_RGB_CAMERA
    // Disable RGB capture in the BufferProcessor before any teardown so that
    // captureRGBFrameThread gates itself immediately if it is restarted by a
    // subsequent setMode() call before start() re-enables it.
    {
        auto adsd3500Sensor =
            std::dynamic_pointer_cast<Adsd3500Sensor>(m_depthSensor);
        if (adsd3500Sensor) {
            auto *bufProc = dynamic_cast<BufferProcessor *>(
                adsd3500Sensor->getBufferProcessor());
            if (bufProc) {
                bufProc->enableRGBCapture(false);
            }
        }
    }
#endif

    // Stop depth sensor first — this calls stopThreads() which joins the RGB
    // capture thread, ensuring captureRGBFrameThread has exited before we stop
    // the RGB sensor.
    status = m_depthSensor->stop();
    if (status != aditof::Status::OK) {
        LOG(INFO) << "Failed to stop camera!";
    }

#ifdef HAS_RGB_CAMERA
    if (m_rgbSensor && m_rgbSensor->isCapturing()) {
        m_rgbSensor->stop();
    }
#endif

    m_devStreaming = false;

    // After stopping the stream, perform a chip GPIO reset and re-apply
    // hardware configuration (MIPI output speed, deskew).  The ADSD3500
    // clears these transport registers during its internal ISP reset on
    // mode switch.  Resetting here leaves the chip in the same clean state
    // as after initialize(), so the next setMode() + start() sequence
    // mirrors the first-run path and delivers frames correctly.
    if (!m_isOffline && m_adsd3500Hardware) {
        aditof::Status resetStatus = m_adsd3500Hardware->adsd3500_reset();
        m_rawBypassWritten = false;
        if (resetStatus != aditof::Status::OK) {
            LOG(WARNING) << "stop: chip GPIO reset failed (non-fatal)";
        } else {
            resetStatus = m_initManager->applyHardwareConfiguration();
            if (resetStatus != aditof::Status::OK) {
                LOG(WARNING) << "stop: failed to re-apply hardware config "
                                "after reset (non-fatal)";
            }
        }
    }

    return status;
}

/**
 * @brief Retrieves depth processing parameters for a specific mode.
 *
 * Looks up and returns the depth computation INI parameters (such as thresholds,
 * filter settings, etc.) associated with the given frame mode.
 *
 * @param[in] mode Frame mode number to retrieve parameters for.
 * @param[out] params Map populated with parameter name-value pairs for the mode.
 *
 * @return aditof::Status::OK if parameters found and returned;
 *         aditof::Status::INVALID_ARGUMENT if the mode is not in the parameter map.
 */
aditof::Status
CameraItof::getDepthParamtersMap(uint16_t mode,
                                 std::map<std::string, std::string> &params) {
    using namespace aditof;

    return m_config->getDepthParamsForMode(mode, params);

    return Status::INVALID_ARGUMENT;
}

// "xyz_color": R, G, B and an XYZColorStatus per depth pixel.
static aditof::FrameDataDetails xyzColorDetails(uint32_t width,
                                                uint32_t height) {
    aditof::FrameDataDetails details;
    details.type = "xyz_color";
    details.width = width;
    details.height = height;
    details.subelementSize = sizeof(uint8_t);
    details.subelementsPerElement = 4;
    details.bytesCount = width * height * 4;
    return details;
}

// Byte offset of Metadata::frameNumber in a recorded frame (AB header).
static bool depthFrameNumberOffset(const aditof::FrameDetails &details,
                                   uint8_t confBitsPerPixel,
                                   uint8_t abBitsPerPixel, uint32_t &offset) {
    aditof::Frame probe;
    uint16_t *base = nullptr;
    uint16_t *ab = nullptr;
    if (probe.setDetails(details, confBitsPerPixel, abBitsPerPixel) !=
            aditof::Status::OK ||
        probe.getData("frameData", &base) != aditof::Status::OK ||
        probe.getData("ab", &ab) != aditof::Status::OK || !base || !ab) {
        return false;
    }
    offset = static_cast<uint32_t>((ab - base) * sizeof(uint16_t) +
                                   offsetof(aditof::Metadata, frameNumber));
    return true;
}

/**
 * @brief Set the camera operating mode (offline or online path).
 *
 * In offline mode, this initializes the camera state and internal caches
 * from the playback file header obtained via the sensor interface. The
 * input parameter is ignored by design in offline mode, as the recorded
 * file fully specifies the mode and frame layout.
 *
 * In online mode, this validates the requested mode against the list of
 * available sensor modes, applies the corresponding depth-compute INI
 * parameters, commands the ADSD3500 to switch modes, refreshes the
 * `m_modeDetailsCache`, prepares depth/AB/conf output layout in
 * `m_details.frameType`, and (for non-PCM modes) initializes target depth
 * compute and regenerates XYZ tables if enabled.
 *
 * @param mode Requested mode number (used only in online mode).
 * @return Status::OK on success;
 *         Status::INVALID_ARGUMENT if the mode is not supported (online);
 *         other error codes if sensor or compute configuration fails.
 *
 * @note This function updates internal flags (`m_depthEnabled`,
 *       `m_abEnabled`, `m_confEnabled`, `m_xyzEnabled`) via
 *       configureSensorModeDetails(), and may allocate/free XYZ tables.
 *       It also updates `m_details.mode` and `m_details.frameType` to
 *       reflect the active configuration.
 */
aditof::Status CameraItof::setMode(const uint8_t &mode) {
    using namespace aditof;
    Status status = Status::OK;

    if (m_isOffline) {
        bool playbackRotation = false;
        status = m_recordingMgr->loadPlaybackHeader(
            m_modeDetailsCache, m_details, playbackRotation);
        if (status != Status::OK) {
            return status;
        }

        // Use rotation state from recording file
        m_rotationEnabled = playbackRotation;
        LOG(INFO) << "[PLAYBACK] Using rotation state: "
                  << (m_rotationEnabled ? "ENABLED" : "DISABLED");
        m_recordingMgr->getModeFusion(m_fusionConfig);
        m_fusionActive =
            (m_fusionConfig.method != aditof::ModeFusionMethod::None);

        // Set rotation control on sensor for playback
        m_depthSensor->setControl("enableRotation",
                                  m_rotationEnabled ? "1" : "0");

        m_pcmFrame = m_modeDetailsCache.isPCM;
        configureSensorModeDetails();

        // Not part of the recorded frame; filled from the recorded "rgb".
        auto &dd = m_details.frameType.dataDetails;
        auto hasType = [&dd](const char *type) {
            return std::any_of(
                dd.begin(), dd.end(),
                [type](const FrameDataDetails &d) { return d.type == type; });
        };
        if (!m_pcmFrame && hasType("rgb") && hasType("xyz") &&
            !hasType("xyz_color")) {
            dd.emplace_back(xyzColorDetails(m_details.frameType.width,
                                            m_details.frameType.height));
        }

        uint32_t frameNumberOffset = 0;
        auto playback =
            std::dynamic_pointer_cast<PlaybackInterface>(m_depthSensor);
        if (playback && !m_pcmFrame && m_recordingMgr->hasMetadataInAB() &&
            depthFrameNumberOffset(m_details.frameType, m_confBitsPerPixel,
                                   m_abBitsPerPixel, frameNumberOffset)) {
            status = playback->keepOnlyFramesWithRgb(frameNumberOffset);
            if (status != Status::OK) {
                return status;
            }
        }

    } else {

        // Ensure the camera is stopped before reconfiguring the chip.
        // sensor::setMode() would call sensor::stop() internally, but
        // camera_itof::stop() must run first so the GPIO reset and
        // hardware configuration re-application happen before CTRL_SET_MODE.
        if (m_devStreaming) {
            status = stop();
            if (status != Status::OK) {
                LOG(ERROR)
                    << "setMode: failed to stop camera before mode switch";
                return status;
            }
        }

        // A mode change invalidates any DMS/fusion pipeline built for the
        // previous mode; it is rebuilt by the sequence setup if requested.
        if (m_dmsAlternateMode != 0xFF || !m_fusionSequence.empty()) {
            Status altStatus =
                m_depthSensor->disableDynamicModeSwitchingSupport();
            if (altStatus != Status::OK && altStatus != Status::UNAVAILABLE) {
                LOG(WARNING) << "Could not clear DMS alternate-mode pipeline";
            }
        }
        if (!m_fusionSequence.empty() &&
            m_adsd3500Ctrl->setEnableDynamicModeSwitching(false) !=
                Status::OK) {
            LOG(WARNING) << "Could not disable Dynamic Mode Switching used "
                            "by mode fusion";
        }
        m_dmsAlternateMode = 0xFF;
        resetFusionState();
        if (!m_fusionSetupInProgress &&
            m_config->getActiveAlgorithm() == DepthAlgorithm::ModeFusion) {
            m_config->setActiveAlgorithm(DepthAlgorithm::None);
        }

        auto modeIt = std::find_if(m_availableSensorModeDetails.begin(),
                                   m_availableSensorModeDetails.end(),
                                   [&mode](const DepthSensorModeDetails &d) {
                                       return (d.modeNumber == mode);
                                   });

        if (modeIt == m_availableSensorModeDetails.end()) {
            LOG(WARNING) << "Mode: " << (int)mode << " not supported by camera";
            return Status::INVALID_ARGUMENT;
        }

        // Set target mode on sensor BEFORE configureSensorModeDetails() so that
        // runtime config bit depths (abBits, confidenceBits) update the correct
        // mode's m_bitsInAB[]/m_bitsInConf[] arrays for buffer allocation
        m_depthSensor->setControl("targetModeNumber", std::to_string(mode));
        std::map<std::string, std::string> iniKeyValPairs;
        if (m_config->getDepthParamsForMode(mode, iniKeyValPairs) !=
            Status::OK) {
            LOG(ERROR) << "Failed to get depth parameters for mode "
                       << (int)mode;
            return Status::GENERIC_ERROR;
        }
        m_config->setIniKeyValPairs(iniKeyValPairs);

        // Pre-populate modeDetailsCache resolution before configureSensorModeDetails() so
        // it can correctly identify QMP (512x512) vs MP (1024x1024) modes on the very
        // first launch AND when switching from MP→QMP or QMP→MP.  Without this, the
        // stale width from the previous mode causes isQMPMode to evaluate incorrectly,
        // setting abBits=0 for QMP modes and producing a wrong 1536x512 V4L2 format.
        m_modeDetailsCache.baseResolutionWidth = modeIt->baseResolutionWidth;
        m_modeDetailsCache.baseResolutionHeight = modeIt->baseResolutionHeight;

        configureSensorModeDetails();

        // Apply raw bypass mode setting before configuring V4L2 driver
        // Raw bypass is enabled when lensScatterCompensationEnabled is set to "1"
        auto lensScatteringIt =
            iniKeyValPairs.find("lensScatterCompensationEnabled");
        bool rawBypassEnabled = (lensScatteringIt != iniKeyValPairs.end() &&
                                 lensScatteringIt->second == "1");
        // The chip boots with bypass disabled; skip the write unless it changes.
        if (rawBypassEnabled || m_rawBypassWritten) {
            status = adsd3500SetRawBypassMode(rawBypassEnabled);
            if (status != Status::OK) {
                LOG(WARNING) << "Failed to set raw bypass mode";
                return status;
            }
            m_rawBypassWritten = rawBypassEnabled;
        }

        // Set lens scatter compensation flag for buffer allocation
        if (rawBypassEnabled) {
            LOG(INFO) << "Setting lens scatter compensation flag to enabled";
            m_depthSensor->setControl("lensScatterCompensationEnabled", "1");
        } else {
            LOG(INFO) << "Setting lens scatter compensation flag to disabled";
            m_depthSensor->setControl("lensScatterCompensationEnabled", "0");
        }

        // Forward dualPulsatrixSystemEnabled from INI to sensor for V4L2 dimension
        // calculation in MP mode (Pulsatrix appends padding bytes for use cases 1 & 2)
        {
            auto dualPulsatrixIt =
                iniKeyValPairs.find("dualPulsatrixSystemEnabled");
            m_depthSensor->setControl("dualPulsatrixSystemEnabled",
                                      (dualPulsatrixIt != iniKeyValPairs.end())
                                          ? dualPulsatrixIt->second
                                          : "0");
        }

        // Declare rotationValue here for use in both rotation logic and frame details
        std::string rotationValue;

        // Apply VGA rotation setting from JSON config if present
        auto rotationIt = iniKeyValPairs.find("enableRotation");

        // ADTF3066: rotation enabled by default; override only if user loaded JSON
        // Other imagers: rotation disabled by default; respect JSON if present
        if (m_imagerType == aditof::ImagerType::ADTF3066) {
            if (m_userJsonLoaded && rotationIt != iniKeyValPairs.end()) {
                // User explicitly loaded JSON - respect their setting
                rotationValue = rotationIt->second;
                LOG(INFO) << "ADTF3066 rotation overridden by user JSON: "
                          << rotationValue;
            } else {
                // Default: enabled for ADTF3066
                rotationValue = "1";
                LOG(INFO) << "ADTF3066 rotation enabled by default";
            }
        } else {
            if (rotationIt != iniKeyValPairs.end()) {
                rotationValue = rotationIt->second;
                LOG(INFO) << "Rotation from JSON config: " << rotationValue;
            } else {
                rotationValue = "0";
                LOG(INFO) << "Rotation using default: disabled";
            }
        }

        // Store rotation state for XYZ computation and recording
        m_rotationEnabled = (rotationValue == "1");

        // Apply the rotation control before setMode
        m_depthSensor->setControl("enableRotation", rotationValue);

        // The RGB camera sends its image rotated 180° from the calibrated one.
        // Platforms where it is mounted that way (GMSL3) default to on; a
        // loaded camera JSON that sets rgbRotate180 decides otherwise.
        auto rotate180It = iniKeyValPairs.find("rgbRotate180");
        const bool iniRotate180 =
            rotate180It != iniKeyValPairs.end() && rotate180It->second == "1";
        const bool jsonSetsRotate180 =
            m_userJsonLoaded && rotate180It != iniKeyValPairs.end();
        const bool rgbRotate180 =
            jsonSetsRotate180
                ? iniRotate180
                : (iniRotate180 || aditof::platform::Platform::getInstance()
                                       .rgbRotate180ByDefault());
        // Where the pipeline turns the RGB frames upright, the fusion sees the
        // calibrated orientation.
        const bool rgbRotatedUpright =
            m_depthSensor->setControl("rgbRotate180",
                                      rgbRotate180 ? "1" : "0") == Status::OK;
        m_rgbdFusion->setRgbRotated180(rgbRotate180 && !rgbRotatedUpright);

        status = m_depthSensor->setMode(mode);
        if (status != Status::OK) {
            LOG(WARNING) << "Failed to set frame type";
            return status;
        }

        status = m_depthSensor->getModeDetails(mode, m_modeDetailsCache);
        if (status != Status::OK) {
            LOG(ERROR) << "Failed to get frame type details!";
            return status;
        }

        LOG(INFO) << "frameContent for mode " << int(mode) << ": [" << [&]() {
            std::string s;
            for (const auto &f : m_modeDetailsCache.frameContent)
                s += f + " ";
            return s;
        }() << "]";

        // For lens scatter mode: ToFi processes raw input → depth+AB output
        // Frame buffers are sized for processed OUTPUT (1024×1024), not raw input (2048×4608)
        if (rawBypassEnabled) {
            // Frame content reflects processed OUTPUT based on bit configuration
            m_modeDetailsCache.frameContent.clear();

            // Check bitsInPhaseOrDepth (depth is typically always present)
            auto depthBitsIt = iniKeyValPairs.find("bitsInPhaseOrDepth");
            if (depthBitsIt != iniKeyValPairs.end() &&
                depthBitsIt->second != "0") {
                m_modeDetailsCache.frameContent.push_back("depth");
            }

            // Check bitsInAB
            auto abBitsIt = iniKeyValPairs.find("bitsInAB");
            if (abBitsIt != iniKeyValPairs.end() && abBitsIt->second != "0") {
                m_modeDetailsCache.frameContent.push_back("ab");
            }

            // Check bitsInConf
            auto confBitsIt = iniKeyValPairs.find("bitsInConf");
            if (confBitsIt != iniKeyValPairs.end() &&
                confBitsIt->second != "0") {
                m_modeDetailsCache.frameContent.push_back("conf");
            }

            auto xyzIt = iniKeyValPairs.find("xyzEnable");
            if (xyzIt != iniKeyValPairs.end() && xyzIt->second != "0") {
                m_modeDetailsCache.frameContent.push_back("xyz");
            }

            m_modeDetailsCache.frameContent.push_back("metadata");
        }

        m_pcmFrame = m_modeDetailsCache.isPCM;

        uint16_t chipCmd = ADSD3500_CMD_MODE_SWITCH_BASE;
        chipCmd += mode;
        status = m_adsd3500Hardware->adsd3500_write_cmd(
            chipCmd, ADSD3500_CMD_MODE_SWITCH_PAYLOAD, 200000);
        if (status != Status::OK) {
            LOG(ERROR) << "Failed to switch mode in chip using host commands!";
            return status;
        }

        setDepthIniParams(m_config->getIniKeyValPairs(), false);
        configureSensorModeDetails();

#ifdef HAS_RGB_CAMERA
        // "rgb" is coloured from the points, which PCM modes have none of.
        auto rgbCfgIt = iniKeyValPairs.find("rgbCameraEnable");
        m_rgbOutputs =
            m_rgbEnabled &&
            (rgbCfgIt == iniKeyValPairs.end() || rgbCfgIt->second != "0") &&
            !m_pcmFrame;
        if (m_rgbOutputs) {
            auto &fc = m_modeDetailsCache.frameContent;
            // Insert "rgb" before "metadata" (always last in frameContent)
            auto metaIt =
                std::find(fc.begin(), fc.end(), std::string("metadata"));
            fc.insert(metaIt, "rgb");

            if (m_rgbSensor) {
                status = m_rgbSensor->initialize();
                if (status != Status::OK) {
                    LOG(ERROR) << "RGB sensor initialization failed";
                    return status;
                }
            }
        }
#endif

        m_details.mode = mode;

        if (!m_fusionSetupInProgress) {
            const auto &paramsForLogging = m_config->getIniKeyValPairs();
            LOG(INFO)
                << "Using the following configuration parameters for mode "
                << int(mode);
            for (auto param : paramsForLogging) {
                LOG(INFO) << param.first << " : " << param.second;
            }
        }

        if (m_config->getMetadataInAB() > 0) {
            if (!m_pcmFrame) {
                status =
                    adsd3500SetEnableMetadatainAB(m_config->getMetadataInAB());
                if (status != Status::OK) {
                    LOG(ERROR) << "Failed to set enableMetaDatainAB.";
                    return status;
                }
                LOG(INFO)
                    << "Metadata in AB is enabled and it is stored in the "
                       "first 128 bytes.";

            } else {
                status = adsd3500SetEnableMetadatainAB(0);
                if (status != Status::OK) {
                    LOG(ERROR) << "Failed to disable enableMetaDatainAB.";
                    return status;
                }
                LOG(INFO) << "Metadata in AB is disabled for this frame type.";
            }

        } else {
            status = adsd3500SetEnableMetadatainAB(m_config->getMetadataInAB());
            if (status != Status::OK) {
                LOG(ERROR) << "Failed to set enableMetaDatainAB.";
                return status;
            }

            LOG(WARNING) << "Metadata in AB is disabled.";
        }

        // Store the frame details in camera details
        // When 90° rotation is enabled, the pixel data is transposed:
        // the SDK buffer layout becomes H×W, so report swapped dimensions.
        bool rotationEnabled = (rotationValue == "1");
        uint32_t reportedWidth = m_modeDetailsCache.baseResolutionWidth;
        uint32_t reportedHeight = m_modeDetailsCache.baseResolutionHeight;
        if (rotationEnabled) {
            std::swap(reportedWidth, reportedHeight);
        }

        m_details.mode = mode;
        m_details.frameType.width = reportedWidth;
        m_details.frameType.height = reportedHeight;
        m_details.frameType.totalCaptures = 1;
        m_details.frameType.cameraMode = std::to_string(mode);
        m_details.frameType.dataDetails.clear();
        for (const auto &item : m_modeDetailsCache.frameContent) {
            if (item == "xyz" && !m_xyzEnabled) {
                continue;
            }

            FrameDataDetails fDataDetails;
            fDataDetails.type = item;
            fDataDetails.width = reportedWidth;
            fDataDetails.height = reportedHeight;
            fDataDetails.subelementSize = sizeof(uint16_t);
            fDataDetails.subelementsPerElement = 1;

            if (item == "xyz") {
                fDataDetails.subelementsPerElement = 3;
            } else if (item == "raw") {
                fDataDetails.width = m_modeDetailsCache.frameWidthInBytes;
                fDataDetails.height = m_modeDetailsCache.frameHeightInBytes;
                fDataDetails.subelementSize = 1;
                fDataDetails.subelementsPerElement = 1;
            } else if (item == "metadata") {
                fDataDetails.subelementSize = 1;
                fDataDetails.width = 128;
                fDataDetails.height = 1;
            } else if (item == "conf") {
                fDataDetails.subelementSize = sizeof(float);
            } else if (item == "rgb") {
                // RGB image as the depth camera sees it: B, G, R per depth pixel
                fDataDetails.subelementSize = sizeof(uint8_t);
                fDataDetails.subelementsPerElement = 3;
            }
            fDataDetails.bytesCount = fDataDetails.width * fDataDetails.height *
                                      fDataDetails.subelementSize *
                                      fDataDetails.subelementsPerElement;

            m_details.frameType.dataDetails.emplace_back(fDataDetails);
        }

        // Derived in requestFrame(), so it is not part of frameContent and is
        // never recorded; last so no sensor data offset moves.
        if (m_rgbOutputs && m_xyzEnabled) {
            m_details.frameType.dataDetails.emplace_back(
                xyzColorDetails(reportedWidth, reportedHeight));
        }

        // Build frameType.type as "_"-joined channel names (e.g. "depth_conf_xyz")
        // so callers can identify active channels from getDetails() without
        // iterating dataDetails.
        {
            std::string ftype;
            for (const auto &d : m_details.frameType.dataDetails) {
                if (d.type == "metadata")
                    continue;
                if (!ftype.empty())
                    ftype += '_';
                ftype += d.type;
            }
            m_details.frameType.type = ftype;
        }

        // We want computed frames (Depth & AB). Tell target to initialize depth compute
        // Skip this for raw bypass mode (no ToF processing)
        // Exception: lens scatter mode needs TofiCompute to process raw Bayer input
        // Reuse iniKeyValPairs from line 660 (already set to current mode's params)
        auto lensScatterIt =
            iniKeyValPairs.find("lensScatterCompensationEnabled");
        bool lensScatterEnabled = (lensScatterIt != iniKeyValPairs.end() &&
                                   lensScatterIt->second == "1");

        if (!m_pcmFrame &&
            (!m_modeDetailsCache.isRawBypass || lensScatterEnabled)) {
            std::map<std::string, std::string> currentModeParams;
            if (m_config->getDepthParamsForMode(mode, currentModeParams) !=
                Status::OK) {
                LOG(ERROR) << "Mode " << (int)mode
                           << " not found in depth params map";
                return Status::INVALID_ARGUMENT;
            }

            // Fusion is only ever enabled by setModeFusion(), which rebuilds
            // the context after this mode switch.
            auto fusionIt = currentModeParams.find("modeFusionEnabled");
            if (fusionIt != currentModeParams.end() &&
                fusionIt->second != "0") {
                LOG(INFO) << "modeFusionEnabled ignored for single-mode "
                             "streaming of mode "
                          << (int)mode;
                fusionIt->second = "0";
            }

            aditof::Status localStatus =
                initPrimaryDepthCompute(currentModeParams);
            if (localStatus != aditof::Status::OK) {
                LOG(ERROR) << "Failed to initialize depth compute on target!";
                return localStatus;
            }

            if (!m_isOffline) {
                std::string depthComputeStatus;
                localStatus = m_depthSensor->getControl(
                    "depthComputeOpenSource", depthComputeStatus);
                if (localStatus == aditof::Status::OK) {
                    if (depthComputeStatus == "0") {
                        LOG(INFO)
                            << "Using closed source depth compute library.";
                    } else {
                        LOG(INFO) << "Using open source depth compute library.";
                    }
                } else {
                    LOG(ERROR)
                        << "Failed to get depth compute version from target!";
                }
            }
        }

        // XYZ tables, mode dependent; "rgb" needs them even without "xyz"
        if ((m_xyzEnabled || m_rgbOutputs) && !m_pcmFrame) {
            uint8_t _mode = m_modeDetailsCache.modeNumber;

            const int GEN_XYZ_ITERATIONS = 20;
            TofiXYZDealiasData dealias;
            m_calibrationMgr->getXYZDealiasData(_mode, dealias);
            TofiXYZDealiasData *pDealias = &dealias;

            m_calibrationMgr->cleanupXYZtables();
            XYZTable xyzTable = m_calibrationMgr->getXYZTable();
            int ret = Algorithms::GenerateXYZTables(
                &xyzTable.p_x_table, &xyzTable.p_y_table, &xyzTable.p_z_table,
                &(pDealias->camera_intrinsics), pDealias->n_sensor_rows,
                pDealias->n_sensor_cols,
                m_modeDetailsCache.baseResolutionHeight,
                m_modeDetailsCache.baseResolutionWidth, pDealias->n_offset_rows,
                pDealias->n_offset_cols, pDealias->row_bin_factor,
                pDealias->col_bin_factor, GEN_XYZ_ITERATIONS);
            m_calibrationMgr->setXYZTable(xyzTable);
            if (ret != 0 || !xyzTable.p_x_table || !xyzTable.p_y_table ||
                !xyzTable.p_z_table) {
                LOG(ERROR) << "Failed to generate the XYZ tables";
                return Status::GENERIC_ERROR;
            }

            // Rotate XYZ tables if rotation is enabled
            if (m_rotationEnabled) {
                const bool ccw = aditof::platform::Platform::getInstance()
                                     .isToFRotationCCW();
                LOG(INFO) << "Rotating XYZ tables 90° " << (ccw ? "CCW" : "CW")
                          << " for mode " << (int)mode;
                rotateXYZTables(&xyzTable.p_x_table, &xyzTable.p_y_table,
                                &xyzTable.p_z_table,
                                m_modeDetailsCache.baseResolutionWidth,
                                m_modeDetailsCache.baseResolutionHeight, ccw);
                m_calibrationMgr->setXYZTable(xyzTable);
                LOG(INFO) << "XYZ tables rotated successfully";
            }
        }

        // If a Dynamic Mode Switching sequences has been loaded from config file then configure ADSD3500
        const auto &dmsSequence = m_config->getDmsSequence();
        if (dmsSequence.size() > 0) {
            // The mode-switch chip command above clears MIPI/deskew transport
            // registers (same as a full reset); reapply them as done for
            // normal frame capture before the DMS registers are touched.
            status = m_initManager->applyHardwareConfiguration();
            if (status != Status::OK) {
                LOG(WARNING) << "Could not reapply hardware configuration "
                                "before Dynamic Mode Switching setup";
                return status;
            }

            // Chip bus needs to settle after the mode-switch reset above before
            // it will reliably accept the DMS burst-payload command.
            std::this_thread::sleep_for(std::chrono::milliseconds(300));

            status = this->adsd3500setEnableDynamicModeSwitching(true);
            if (status != Status::OK) {
                LOG(WARNING) << "Could not enable 'Dynamic Mode Switching.";
                return status;
            }

            status =
                this->adsds3500setDynamicModeSwitchingSequence(dmsSequence);
            // Note: sequence will be reloaded from config on next setMode if needed
            if (status != Status::OK) {
                LOG(WARNING) << "Could not set a sequence for the 'Dynamic "
                                "Mode Switching'.";
                return status;
            }
        }
    }

    return status;
}

/**
 * @brief Retrieves the current depth processing parameters from the sensor.
 *
 * Queries the underlying depth sensor for the frame processing parameters
 * currently active (only valid in online mode).
 *
 * @param[out] params Map to be populated with the current processing parameters.
 *
 * @return aditof::Status::OK if parameters retrieved successfully;
 *         aditof::Status::GENERIC_ERROR if called in offline mode or sensor fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status
CameraItof::getFrameProcessParams(std::map<std::string, std::string> &params) {

    aditof::Status status = aditof::Status::OK;

    assert(!m_isOffline);

    status = m_depthSensor->getDepthComputeParams(params);
    if (status != aditof::Status::OK) {
        LOG(ERROR) << "get ini parameters failed.";
    }

    return status;
}

/**
 * @brief Sets depth processing parameters on the sensor (online mode only).
 *
 * Applies depth computation parameter overrides to the underlying depth sensor.
 * Parameter changes take effect immediately; applying changes while streaming
 * is not recommended.
 *
 * @param[in] params Map of parameter name-value pairs to apply to the sensor.
 * @param[in] mode Target mode: if >= 0, params are merged into that mode's
 *                 stored config (and applied live when it is the active mode);
 *                 if < 0, applied to the currently active mode only.
 *
 * @return aditof::Status::OK if parameters applied successfully;
 *         aditof::Status::GENERIC_ERROR if called in offline mode or sensor fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status
CameraItof::setFrameProcessParams(std::map<std::string, std::string> &params,
                                  int32_t mode) {
    aditof::Status status = aditof::Status::OK;

    if (m_isOffline) {
        return aditof::Status::GENERIC_ERROR; // Invalid call
    }

    // A specific mode can be targeted (e.g. tuning each half of a fusion
    // pair): merge the params into that mode's stored config so the next
    // context (re)build picks them up. If it is also the currently active
    // mode, push them live to the hardware as well.
    if (mode >= 0) {
        uint16_t targetMode = static_cast<uint16_t>(mode);
        std::map<std::string, std::string> merged;
        m_config->getDepthParamsForMode(targetMode, merged);
        for (const auto &kv : params) {
            merged[kv.first] = kv.second;
        }
        status = m_config->setDepthParamsForMode(targetMode, merged);

        if (static_cast<int32_t>(m_details.mode) == mode) {
            if (m_devStreaming)
                LOG(WARNING) << "Setting camera parameters while streaming is "
                                "not recommended";
            aditof::Status live = setDepthIniParams(params);
            if (live != aditof::Status::OK) {
                LOG(ERROR) << "Failed to set ini parameters on ADSD3500";
                status = live;
            }
        }
        return status;
    }

    if (m_devStreaming)
        LOG(WARNING) << "Setting camera parameters while streaming is one is "
                        "not recommended";
    status = setDepthIniParams(params);
    if (status != aditof::Status::OK) {
        LOG(ERROR) << "Failed to set ini parameters on ADSD3500";
    }
    return status;
}

/**
 * @brief Sets the offline playback file (offline mode only).
 *
 * Configures the file path for frame playback in offline mode. This must be
 * called before calling setMode() in offline operation.
 *
 * @param[in] filePath Path to the recorded frame file to play back.
 *
 * @return aditof::Status::OK if file set successfully;
 *         aditof::Status::GENERIC_ERROR if called in online mode.
 *
 * @note This function is only valid in offline mode.
 */
aditof::Status CameraItof::setPlaybackFile(std::string &filePath) {
    if (!m_isOffline) {
        return aditof::Status::GENERIC_ERROR; // Invalid call
    }
    return m_recordingMgr->setPlaybackFile(filePath);
}

/**
 * @brief Starts recording frames to a file (online mode only).
 *
 * Begins capturing and writing depth frames to a file in the specified location.
 * The file header contains frame metadata (mode details, XYZ parameters, etc.)
 * followed by raw frame data. Recording continues until stopRecording() is called.
 *
 * @param[in] filePath Destination file path for the recorded frame data.
 *
 * @return aditof::Status::OK if recording started successfully;
 *         aditof::Status::GENERIC_ERROR if called in offline mode or file I/O fails;
 *         aditof::Status::INVALID_ARGUMENT if mode is not supported.
 *
 * @note This function is only valid in online mode.
 * @note The file format includes a header with camera configuration and frame details.
 */
aditof::Status CameraItof::startRecording(std::string &filePath) {
    if (m_isOffline) {
        return aditof::Status::GENERIC_ERROR; // Invalid call
    }

    uint8_t rgbdCalibration[RecordingManager::RGBD_CALIBRATION_SIZE];
    const bool haveRgbdCalibration =
        m_rgbdCalibBuf.size() == RecordingManager::RGBD_CALIBRATION_SIZE;
    if (haveRgbdCalibration) {
        composeRGBDCalibration(rgbdCalibration);
    }

    aditof::ModeFusionConfig fusion = m_fusionConfig;
    if (!m_fusionActive) {
        fusion.method = aditof::ModeFusionMethod::None;
    }
    aditof::Status status = m_recordingMgr->startRecording(
        filePath, m_cameraFps, m_details, m_modeDetailsCache,
        m_availableSensorModeDetails, m_depthEnabled, m_abEnabled,
        m_confEnabled, m_xyzEnabled, m_rotationEnabled, fusion,
        haveRgbdCalibration ? rgbdCalibration : nullptr);

    // Rotation state is now stored in recording header via RecordingManager
    if (status == aditof::Status::OK) {
        LOG(INFO) << "[RECORDING] Started recording with rotation "
                  << (m_rotationEnabled ? "ENABLED" : "DISABLED");
    }

    return status;
}

/**
 * @brief Stops recording frames to file (online mode only).
 *
 * Terminates the ongoing recording session and closes the output file.
 *
 * @return aditof::Status::OK if recording stopped successfully;
 *         aditof::Status::GENERIC_ERROR if called in offline mode or sensor fails.
 *
 * @note This function is only valid in online mode.
 */
aditof::Status CameraItof::stopRecording() {
    if (m_isOffline) {
        return aditof::Status::GENERIC_ERROR; // Invalid call
    }
    return m_recordingMgr->stopRecording();
}

uint32_t CameraItof::getRecordedFrameCount() const {
#ifdef ADITOF_ON_TARGET
    auto adsd3500Sensor =
        std::dynamic_pointer_cast<Adsd3500Sensor>(m_depthSensor);
    if (adsd3500Sensor) {
        return adsd3500Sensor->getRecordedFrameCount();
    }
#endif
    return 0;
}

void CameraItof::setRGBSensorInfo(const std::string &devicePath,
                                  bool isDetected) {
#ifdef HAS_RGB_CAMERA
    m_rgbStatus.path = devicePath;
    m_rgbStatus.detected = isDetected;
    if (!isDetected || devicePath.empty()) {
        return;
    }
    LOG(INFO) << "RGB sensor detected at: " << devicePath;

    // Open the RGB sensor
    aditof::RGBSensorConfig rgbConfig;
    rgbConfig.devicePath = devicePath;
    // Full sensor, the size the RGB intrinsics are calibrated at.
    const auto &fullSensor =
        aditof::RGB_MODES[static_cast<int>(aditof::RGBMode::MODE_0_1920x1200)];
    rgbConfig.mode = fullSensor.mode_index;
    rgbConfig.width = fullSensor.width;
    rgbConfig.height = fullSensor.height;
    switch (aditof::platform::Platform::getInstance()
                .getRgbEmbeddedDataLocation()) {
    case 1:
        rgbConfig.embeddedData = aditof::RGBEmbeddedDataLocation::BUFFER_START;
        break;
    case 2:
        rgbConfig.embeddedData = aditof::RGBEmbeddedDataLocation::BUFFER_END;
        break;
    default:
        rgbConfig.embeddedData = aditof::RGBEmbeddedDataLocation::NONE;
        break;
    }
    m_rgbSensor = std::make_unique<aditof::RGBSensor>();
    m_rgbStatus.openStatus = m_rgbSensor->open(rgbConfig);
    if (m_rgbStatus.openStatus != aditof::Status::OK) {
        LOG(ERROR) << "Failed to open RGB sensor at " << devicePath;
        m_rgbSensor.reset();
        return;
    }
    m_rgbStatus.enabled = true;
    m_rgbEnabled = true;
    LOG(INFO) << "RGB sensor opened successfully at " << devicePath;
    // BufferProcessor wiring (setRGBSensor + enableRGBCapture) is deferred
    // to start(), which orders the RGB and depth start for the active backend.
#else
    (void)devicePath;
    (void)isDetected;
#endif
}

/**
 * @brief Resets INI parameters to defaults for a specific mode.
 *
 * Sends a command to the ADSD3500 to reset all depth computation parameters
 * for the given mode back to firmware defaults.
 *
 * @param[in] mode Frame mode number to reset parameters for.
 *
 * @return aditof::Status::OK if reset command sent successfully;
 *         error codes from depth sensor if command fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500ResetIniParamsForMode(const uint16_t mode) {
    aditof::Status status = aditof::Status::OK;

    assert(!m_isOffline);

    status =
        m_adsd3500Hardware->adsd3500_write_cmd(ADSD3500_REG_MODE_SELECT, mode);

    return status;
}

/**
 * @brief Retrieves the list of supported frame modes.
 *
 * Returns the list of frame modes (resolutions and configurations) supported
 * by the camera hardware and firmware.
 *
 * @param[out] availableModes Vector to be populated with supported mode numbers.
 *
 * @return aditof::Status::OK on success;
 *         aditof::Status::OK (with empty list) in offline mode.
 */
aditof::Status
CameraItof::getAvailableModes(std::vector<uint8_t> &availableModes) const {
    using namespace aditof;
    Status status = Status::OK;

    if (m_isOffline) {
        availableModes.clear();
    } else {
        availableModes.clear();

        for (const auto &mode : m_availableModes) {
            availableModes.emplace_back(mode);
        }
    }

    return status;
}

/**
 * @brief Retrieves and processes a depth frame from the sensor.
 *
 * Acquires a frame from the underlying depth sensor and populates the provided
 * Frame object with depth, AB, XYZ, RGB (when enabled), and metadata components based on current
 * mode settings and enabled features.
 *
 * @details
 * The function performs the following operations:
 * - Validates and initializes frame buffer from either "frameData" (MP modes) or
 *   "ab" (QMP modes) based on PCM frame flag
 * - Retrieves actual frame data from depth sensor via V4L2/ISP pipeline
 * - Computes XYZ coordinates from depth data if enabled and buffers allocated
 * - Clears disabled data channels (depth/AB) to ensure clean output
 * - Extracts or generates metadata (128-byte header) and populates frame
 *
 * All buffer pointers are validated before use to prevent memory corruption.
 * Metadata struct size is verified at compile-time to fit within AB frame header.
 *
 * @param[in,out] frame Pointer to Frame object to populate. Must be non-null.
 *                       On return, contains depth, AB, XYZ, and metadata based
 *                       on enabled channels and current mode settings.
 * @param[in] index Reserved parameter for multi-frame operations (default: 0).
 *                  Currently unused; provided for API compatibility.
 *
 * @return aditof::Status::OK on successful frame acquisition and processing.
 *         aditof::Status::INVALID_ARGUMENT if frame pointer is null.
 *         aditof::Status::GENERIC_ERROR if frame buffer allocation fails or
 *                                        frame data location is null despite
 *                                        successful getData() call.
 *         Sensor error status codes from depth sensor operations (getFrame calls).
 *
 * @note Single-threaded access only. Caller must ensure exclusive access to
 *       requestFrame during camera streaming.
 *
 * @note Memory safety: This function is hardened with comprehensive pointer
 *       validation and bounds checking. Metadata struct size is enforced at
 *       compile-time to prevent buffer overread from AB frame header.
 *
 * @see CameraItof::getDetails() for frame type information
 * @see buffer_processor.cpp for V4L2 frame acquisition details
 * @see Algorithms::ComputeXYZ() for XYZ coordinate generation
 */
aditof::Status CameraItof::requestFrame(aditof::Frame *frame, uint32_t index) {
    using namespace aditof;

#ifdef HAS_RGB_CAMERA
    BufferProcessor *rgbBufProc = nullptr;
    if (!m_isOffline && m_rgbStatus.enabled && m_rgbSensor) {
        auto adsd3500Sensor =
            std::dynamic_pointer_cast<Adsd3500Sensor>(m_depthSensor);
        if (adsd3500Sensor) {
            rgbBufProc = dynamic_cast<BufferProcessor *>(
                adsd3500Sensor->getBufferProcessor());
        }
    }
#endif

    while (true) {
        aditof::Status status = m_frameAcqManager->requestFrame(
            frame, index, m_details.frameType, m_modeDetailsCache, m_isOffline,
            m_pcmFrame, m_depthEnabled, m_abEnabled, m_confEnabled,
            m_xyzEnabled, m_confBitsPerPixel, m_abBitsPerPixel,
            m_depthBitsPerPixel);
        if (status != aditof::Status::OK || frame == nullptr) {
            return status;
        }

        // Dynamic Mode Switching: the chip's embedded per-frame metadata can
        // land at the wrong buffer offset when the alternate mode's
        // resolution differs from the primary mode's, in which case it reads
        // back as a value that isn't either configured DMS mode. Only patch
        // imagerMode in that case; the buffer processor's own ground-truth
        // tracking (getLastDeliveredFrameMode) lags behind by design (it
        // reflects the previously processed frame) and would otherwise
        // overwrite a correctly alternating, embedded-header-extracted value
        // with a stale one on every other frame.
        Metadata metadata;
        if (frame->getMetadataStruct(metadata) == Status::OK &&
            metadata.imagerMode != m_details.mode &&
            metadata.imagerMode != m_dmsAlternateMode) {
            uint8_t actualMode = 0;
            if (m_depthSensor->getLastDeliveredFrameMode(actualMode) ==
                Status::OK) {
                metadata.imagerMode = actualMode;
                uint16_t *metadataLocation = nullptr;
                if (frame->getData("metadata", &metadataLocation) ==
                        Status::OK &&
                    metadataLocation != nullptr) {
                    memcpy(reinterpret_cast<uint8_t *>(metadataLocation),
                           reinterpret_cast<const uint8_t *>(&metadata),
                           sizeof(metadata));
                }
            }
        }

#ifdef HAS_RGB_CAMERA
        aditof::RGBFrame rgbFrame;
        bool gotRgb = false;
        if (rgbBufProc && frame->haveDataType("rgb")) {
            gotRgb = pairRgbFrame(frame, *rgbBufProc, rgbFrame);
            if (!gotRgb) {
                // Until the first pair, drops fail only after this long.
                constexpr auto rgbStartGrace = std::chrono::seconds(2);
                const bool inStartGrace =
                    !m_rgbSync.paired &&
                    std::chrono::steady_clock::now() - m_rgbSync.started <
                        rgbStartGrace;
                if (++m_rgbSync.consecutiveDrops > MAX_CONSECUTIVE_RGB_DROPS &&
                    !inStartGrace) {
                    // The caller decides whether to stop the camera.
                    LOG(ERROR)
                        << "No RGB frame for " << m_rgbSync.consecutiveDrops
                        << " depth frames in a row";
                    return Status::UNAVAILABLE;
                }
                continue;
            }
            m_rgbSync.consecutiveDrops = 0;
            m_rgbSync.paired = true;
        }
        if (frame->haveDataType("rgb") || frame->haveDataType("xyz_color")) {
            if (m_isOffline) {
                applyRecordedRgb(frame);
            } else if (fillRgbOutputs(frame, gotRgb ? &rgbFrame : nullptr) ==
                           aditof::Status::OK &&
                       gotRgb) {
                recordRgb(frame, rgbFrame);
            }
        }
#endif

        return status;
    }
}

#ifdef HAS_RGB_CAMERA
bool CameraItof::pairRgbFrame(aditof::Frame *frame, BufferProcessor &bufProc,
                              aditof::RGBFrame &rgbFrame) {
    // Measured depth-to-RGB gap never exceeded 100 ms; below 10 fps wait a
    // frame period. 10% on top of either.
    const int64_t periodMs = m_cameraFps > 0 ? 1000 / m_cameraFps : 100;
    const auto rgbTimeout =
        std::chrono::milliseconds(std::max<int64_t>(periodMs, 100) * 11 / 10);
    const size_t depthAhead = bufProc.getReadyDepthFrames();
    const auto waitStart = std::chrono::steady_clock::now();
    const auto deadline = waitStart + rgbTimeout;
    aditof::Metadata depthMeta;
    const bool haveDepthNumber =
        frame->getMetadataStruct(depthMeta) == aditof::Status::OK;
    auto &sync = m_rgbSync;
    uint64_t skippedNow = 0;
    bool gotRgb = false;
    // Pair by frame number: a depth frame lost before it gets here still
    // triggered an RGB frame, so arrival order would shift every later pair.
    while (true) {
        if (sync.heldValid) {
            rgbFrame = std::move(sync.held);
            sync.heldValid = false;
        } else {
            const auto remaining =
                std::max(std::chrono::duration_cast<std::chrono::milliseconds>(
                             deadline - std::chrono::steady_clock::now()),
                         std::chrono::milliseconds(0));
            if (bufProc.getLatestRGBFrame(rgbFrame, remaining) !=
                    aditof::Status::OK ||
                !rgbFrame.isValid()) {
                break;
            }
        }
        if (!haveDepthNumber || !rgbFrame.hasMetadata) {
            gotRgb = true; // no frame numbers: arrival order
            break;
        }
        const uint32_t rgbNumber = rgbFrame.metadata.outputFrameCount;
        if (!sync.haveOffset) {
            sync.offset = rgbNumber - depthMeta.frameNumber;
            sync.haveOffset = true;
            LOG(INFO) << "RGB pairing: RGB frame " << rgbNumber
                      << " pairs with depth frame " << depthMeta.frameNumber;
            gotRgb = true;
            break;
        }
        const int32_t diff = static_cast<int32_t>(
            rgbNumber - (depthMeta.frameNumber + sync.offset));
        if (diff < 0) {
            // A fused frame stands for two depth frames; the RGB frame just
            // before it belongs to the other half.
            if (m_fusionActive && diff == -1) {
                ++sync.fusionPartner;
            } else {
                ++skippedNow; // its depth frame was lost
            }
            continue;
        }
        if (diff > 0) {
            // This depth frame's RGB frame was lost.
            sync.held = std::move(rgbFrame);
            sync.heldValid = true;
            break;
        }
        gotRgb = true;
        break;
    }
    if (skippedNow) {
        sync.skipped += skippedNow;
        LOG(WARNING) << "RGB pairing: skipped " << skippedNow
                     << " RGB frame(s) whose depth frame was lost before "
                        "depth frame "
                     << depthMeta.frameNumber;
    }
    if (gotRgb && (rgbFrame.format != aditof::RGBPixelFormat::BGR ||
                   rgbFrame.stride < rgbFrame.width * 3u ||
                   rgbFrame.data.size() < static_cast<size_t>(rgbFrame.stride) *
                                              rgbFrame.height)) {
        if (!sync.sizeMismatchLogged) {
            LOG(ERROR) << "RGB frame is not a " << rgbFrame.width << "x"
                       << rgbFrame.height << " BGR image ("
                       << rgbFrame.data.size()
                       << " bytes); the RGB data is dropped";
            sync.sizeMismatchLogged = true;
        }
        gotRgb = false;
    }
    const auto waitEnd = std::chrono::steady_clock::now();
    const double waitMs =
        std::chrono::duration<double, std::milli>(waitEnd - waitStart).count();

    ++sync.depthFrames;
    sync.waitSumMs += waitMs;
    sync.waitMaxMs = std::max(sync.waitMaxMs, waitMs);
    sync.depthAheadSum += depthAhead;
    sync.depthAheadMax = std::max(sync.depthAheadMax, depthAhead);

    // The RGB frame ends a few ms after its depth frame and still has to be
    // converted, so a wait is normal; only the summary below reports it.
    if (!gotRgb) {
        ++sync.dropped;
        LOG(WARNING) << "No RGB frame for depth frame "
                     << (haveDepthNumber ? depthMeta.frameNumber : 0)
                     << " (waited " << waitMs << " ms, limit "
                     << rgbTimeout.count() << " ms); depth frame dropped";
    }
    if (waitEnd - sync.lastSummary > std::chrono::seconds(10)) {
        if (sync.lastSummary.time_since_epoch().count() != 0) {
            LOG(INFO) << "RGB sync: " << sync.depthFrames
                      << " depth frames, RGB wait after depth avg "
                      << sync.waitSumMs / sync.depthFrames << " ms max "
                      << sync.waitMaxMs << " ms, dropped " << sync.dropped
                      << ", skipped " << sync.skipped << ", fusion partner "
                      << sync.fusionPartner << ", depth queued ahead avg "
                      << double(sync.depthAheadSum) / sync.depthFrames
                      << " max " << sync.depthAheadMax;
        }
        sync.lastSummary = waitEnd;
    }
    return gotRgb;
}
#endif

#ifdef HAS_RGB_CAMERA
int16_t *CameraItof::frameXyz(aditof::Frame *frame) {
    uint16_t *xyzRaw = nullptr;
    if (frame->haveDataType("xyz") &&
        frame->getData("xyz", &xyzRaw) == aditof::Status::OK && xyzRaw) {
        return reinterpret_cast<int16_t *>(xyzRaw);
    }
    return nullptr;
}

void CameraItof::recordRgb(aditof::Frame *frame,
                           const aditof::RGBFrame &rgbFrame) {
    using namespace aditof;
    auto recordable =
        std::dynamic_pointer_cast<RecordableInterface>(m_depthSensor);
    Metadata meta;
    if (!recordable || frame->getMetadataStruct(meta) != Status::OK) {
        return;
    }
    recordable->writeRgbRecord(
        meta.frameNumber, m_details.frameType.width, m_details.frameType.height,
        rgbFrame.data.data(), rgbFrame.width, rgbFrame.height, rgbFrame.stride);
}

void CameraItof::applyRecordedRgb(aditof::Frame *frame) {
    using namespace aditof;
    auto playback = std::dynamic_pointer_cast<PlaybackInterface>(m_depthSensor);
    Metadata meta;
    if (playback && frame->getMetadataStruct(meta) == Status::OK &&
        playback->readRgbRecord(meta.frameNumber, m_playbackRgb) ==
            Status::OK) {
        // [frameNumber][width][height][rgbWidth][rgbHeight][image]
        const uint32_t *fields =
            reinterpret_cast<const uint32_t *>(m_playbackRgb.data());
        m_rgbdFusion->fuse(
            frame, frameXyz(frame), &m_calibrationMgr->getXYZTable(),
            m_playbackRgb.data() + RGB_RECORD_HEADER_WORDS * sizeof(uint32_t),
            fields[3], fields[4], fields[3] * 3);
        return;
    }
    fillRgbOutputs(frame, nullptr);
}

aditof::Status CameraItof::fillRgbOutputs(aditof::Frame *frame,
                                          const aditof::RGBFrame *rgbFrame) {
    using namespace aditof;

    int16_t *xyz = frameXyz(frame);
    const XYZTable *rays = &m_calibrationMgr->getXYZTable();

    if (rgbFrame) {
        return m_rgbdFusion->fuse(frame, xyz, rays, rgbFrame->data.data(),
                                  rgbFrame->width, rgbFrame->height,
                                  rgbFrame->stride);
    }
    // Size only matters for the projection bounds; no image is read.
    const RGBSensorConfig cfg =
        m_rgbSensor ? m_rgbSensor->getConfig() : RGBSensorConfig();
    return m_rgbdFusion->fuse(frame, xyz, rays, nullptr, cfg.width, cfg.height,
                              0);
}
#endif

/**
 * @brief Retrieves detailed camera information and configuration.
 *
 * Returns camera details including mode, resolution, frame type information,
 * intrinsics, serial number, firmware versions, and other metadata.
 *
 * @param[out] details CameraDetails struct to be populated with camera information.
 *
 * @return aditof::Status::OK.
 */
aditof::Status CameraItof::getDetails(aditof::CameraDetails &details) const {
    using namespace aditof;
    Status status = Status::OK;

    details = m_details;

    return status;
}

/**
 * @brief Retrieves the underlying depth sensor interface.
 *
 * Returns a shared pointer to the DepthSensorInterface used by this camera
 * for V4L2 communication and frame acquisition.
 *
 * @return Shared pointer to the depth sensor interface.
 */
std::shared_ptr<aditof::DepthSensorInterface> CameraItof::getSensor() {
    return m_depthSensor;
}

/**
 * @brief Retrieves the list of available camera control strings.
 *
 * Returns the names of all camera controls that can be queried or modified
 * via setControl() and getControl().
 *
 * @param[out] controls Vector to be populated with control name strings.
 *
 * @return aditof::Status::OK.
 */
aditof::Status
CameraItof::getAvailableControls(std::vector<std::string> &controls) const {
    using namespace aditof;
    Status status = Status::OK;

    controls.clear();
    controls.reserve(m_controls.size());
    for (const auto &item : m_controls) {
        controls.emplace_back(item.first);
    }

    return status;
}

/**
 * @brief Sets a camera control to a specified value.
 *
 * Modifies a camera control setting. If the value is "call", invokes the
 * control as a callable function. Otherwise, stores the value for the control.
 *
 * @param[in] control Name of the control to set.
 * @param[in] value Value to set (or "call" to invoke as a function).
 *
 * @return aditof::Status::OK if control set successfully;
 *         aditof::Status::INVALID_ARGUMENT if control is unsupported.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::setControl(const std::string &control,
                                      const std::string &value) {
    using namespace aditof;
    Status status = Status::OK;

    assert(!m_isOffline);

    if (m_controls.count(control) > 0) {
        if (value == "call") {
            status = m_noArgCallables.at(control)();
        } else {
            m_controls[control] = value;
        }
    } else {
        LOG(WARNING) << "Unsupported control";
        status = Status::INVALID_ARGUMENT;
    }

    return status;
}

/**
 * @brief Retrieves the current value of a camera control.
 *
 * Queries the current setting of a named camera control.
 *
 * @param[in] control Name of the control to query.
 * @param[out] value Current value of the control.
 *
 * @return aditof::Status::OK if control retrieved successfully;
 *         aditof::Status::INVALID_ARGUMENT if control is unsupported.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::getControl(const std::string &control,
                                      std::string &value) const {
    using namespace aditof;
    Status status = Status::OK;

    assert(!m_isOffline);

    if (m_controls.count(control) > 0) {
        value = m_controls.at(control);
    } else {
        LOG(WARNING) << "Unsupported control";
        return Status::INVALID_ARGUMENT;
    }

    return status;
}

/**
 * @brief Reads the module serial number from the sensor.
 *
 * Retrieves the 32-byte serial number programmed in the ADSD3500 module.
 * Supports caching to avoid repeated sensor reads. Requires firmware version 4710+.
 *
 * @param[out] serialNumber String populated with the 32-byte serial number.
 * @param[in] useCacheValue If true, returns cached value if available; defaults to true.
 *
 * @return aditof::Status::OK if serial read successfully;
 *         aditof::Status::UNAVAILABLE if firmware does not support serial read;
 *         aditof::Status::GENERIC_ERROR if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::readSerialNumber(std::string &serialNumber,
                                            bool useCacheValue) {
    using namespace aditof;
    Status status = Status::OK;

    assert(!m_isOffline);

    if (m_adsd3500FwVersionInt < 4710) {
        LOG(WARNING) << "Serial read is not supported in this firmware!";
        return Status::UNAVAILABLE;
    }

    if (useCacheValue) {
        if (m_details.serialNumber.empty()) {
            LOG(INFO)
                << "No serial number stored in cache. Reading from memory.";
        } else {
            serialNumber = m_details.serialNumber;
            return status;
        }
    }

    uint8_t serial[32] = {0};

    status = m_adsd3500Hardware->adsd3500_read_payload_cmd(0x19, serial, 32);
    if (status != aditof::Status::OK) {
        LOG(ERROR) << "Failed to read serial number!";
        return status;
    }

    m_details.serialNumber = std::string(reinterpret_cast<char *>(serial), 32);
    serialNumber = m_details.serialNumber;

    return status;
}

// Image rotations an intrinsics set can be expressed in.
enum class IntrinsicsRotation { CW90, CCW90, R180 };

// Intrinsics (floats 0-13: fx,fy,cx,cy,codx,cody,k1-k6,p2,p1) of a W x H
// image, expressed in the same image rotated by @p rotation. Radial terms are
// unchanged; the centre of distortion and the tangential terms follow the
// normalised-coordinate change of the rotation.
static void rotateIntrinsics(float f[14], uint32_t width, uint32_t height,
                             IntrinsicsRotation rotation) {
    const float fx = f[0], fy = f[1], cx = f[2], cy = f[3];
    const float codx = f[4], cody = f[5], p2 = f[12], p1 = f[13];
    const float maxX = static_cast<float>(width) - 1.0f;
    const float maxY = static_cast<float>(height) - 1.0f;

    switch (rotation) {
    case IntrinsicsRotation::CW90:
        // (x,y) -> (-y,x)
        f[0] = fy;
        f[1] = fx;
        f[2] = maxY - cy;
        f[3] = cx;
        f[4] = -cody;
        f[5] = codx;
        f[13] = p2;  // p1' = p2
        f[12] = -p1; // p2' = -p1
        break;
    case IntrinsicsRotation::CCW90:
        // (x,y) -> (y,-x)
        f[0] = fy;
        f[1] = fx;
        f[2] = cy;
        f[3] = maxX - cx;
        f[4] = cody;
        f[5] = -codx;
        f[13] = -p2; // p1' = -p2
        f[12] = p1;  // p2' = p1
        break;
    case IntrinsicsRotation::R180:
        // (x,y) -> (-x,-y)
        f[2] = maxX - cx;
        f[3] = maxY - cy;
        f[4] = -codx;
        f[5] = -cody;
        f[13] = -p1;
        f[12] = -p2;
        break;
    }
}

#ifdef HAS_RGB_CAMERA
// 0x30 has no RGB resolution field; a principal point far from the image
// centre usually means the RGB intrinsics were calibrated at another size.
static void warnIfRGBPrincipalPointOff(const uint8_t data[160], uint32_t width,
                                       uint32_t height) {
    constexpr float kMaxOffsetFraction = 0.05f;
    float cx = 0.f, cy = 0.f;
    std::memcpy(&cx, data + 16 * sizeof(float), sizeof(float));
    std::memcpy(&cy, data + 17 * sizeof(float), sizeof(float));
    const float centreX = 0.5f * static_cast<float>(width - 1);
    const float centreY = 0.5f * static_cast<float>(height - 1);
    if (std::fabs(cx - centreX) > kMaxOffsetFraction * width ||
        std::fabs(cy - centreY) > kMaxOffsetFraction * height) {
        LOG(WARNING) << "RGB principal point (" << cx << ", " << cy
                     << ") is far from the centre of the " << width << "x"
                     << height
                     << " RGB image; the RGB calibration may be for another "
                        "resolution";
    }
}
#endif

// The 0x30 ToF intrinsics are the full-sensor ones; binning and crop are
// applied the same way as for the XYZ tables.
static void toModeToFIntrinsics(float f[14], const TofiXYZDealiasData &mode) {
    const float colBin = mode.col_bin_factor ? mode.col_bin_factor : 1;
    const float rowBin = mode.row_bin_factor ? mode.row_bin_factor : 1;
    f[0] /= colBin;
    f[1] /= rowBin;
    f[2] = f[2] / colBin - mode.n_offset_cols;
    f[3] = f[3] / rowBin - mode.n_offset_rows;
}

static void warnIfToFIntrinsicsDiffer(const float chip30[14],
                                      const CameraIntrinsics &chip01) {
    float f01[14];
    std::memcpy(f01, &chip01, sizeof(f01));
    for (int i = 0; i < 14; ++i) {
        if (std::fabs(chip30[i] - f01[i]) > 1e-6f + 1e-4f * std::fabs(f01[i])) {
            LOG(WARNING) << "ToF intrinsics from 0x30 differ from 0x01 (float "
                         << i << ": " << chip30[i] << " vs " << f01[i]
                         << "); coregistration uses 0x30";
            return;
        }
    }
}

void CameraItof::composeRGBDCalibration(uint8_t data[160]) const {
    std::memcpy(data, m_rgbdCalibBuf.data(),
                RecordingManager::RGBD_CALIBRATION_SIZE);

    float tof[14];
    std::memcpy(tof, data, sizeof(tof));
    TofiXYZDealiasData modeData;
    if (m_calibrationMgr->getXYZDealiasData(m_modeDetailsCache.modeNumber,
                                            modeData) == aditof::Status::OK) {
        toModeToFIntrinsics(tof, modeData);
    }
    // Chip ToF intrinsics are in the sensor's native frame; express them in
    // the rotated frames the SDK delivers.
    const bool tofCCW =
        aditof::platform::Platform::getInstance().isToFRotationCCW();
    if (m_rotationEnabled && m_modeDetailsCache.baseResolutionHeight > 0) {
        rotateIntrinsics(tof, m_modeDetailsCache.baseResolutionWidth,
                         m_modeDetailsCache.baseResolutionHeight,
                         tofCCW ? IntrinsicsRotation::CCW90
                                : IntrinsicsRotation::CW90);
    }
    std::memcpy(data, tof, sizeof(tof));
}

aditof::Status CameraItof::readRGBDCalibrationFromChip(uint8_t data[160]) {
    using namespace aditof;

    if (m_isOffline) {
        if (!m_recordingMgr->getRGBDCalibration(data)) {
            LOG(INFO) << "readRGBDCalibrationFromChip: the recording has no "
                         "RGBD calibration";
            return Status::UNAVAILABLE;
        }
        return Status::OK;
    }

    // Return cached buffer if already read this session.
    if (m_rgbdCalibBuf.size() != RecordingManager::RGBD_CALIBRATION_SIZE &&
        rgbdCalibrationFileOverride()) {
        // 104-byte file = floats 14-39 of the 0x30 response; floats 0-13
        // (ToF intrinsics) come from the firmware mode data, as with 0x30.
        constexpr size_t kTofBytes = 14 * sizeof(float);
        constexpr size_t kFileBytes =
            RecordingManager::RGBD_CALIBRATION_SIZE - kTofBytes;
        const char *path = rgbdCalibrationFileOverride();
        std::ifstream file(path, std::ios::binary);
        uint8_t raw[RecordingManager::RGBD_CALIBRATION_SIZE] = {};
        TofiXYZDealiasData modeData;
        if (!file.read(reinterpret_cast<char *>(raw + kTofBytes), kFileBytes) ||
            file.peek() != std::char_traits<char>::eof()) {
            LOG(ERROR) << "ADITOF_RGBD_CALIBRATION_FILE " << path
                       << " is not a " << kFileBytes
                       << "-byte RGBD calibration blob";
            return Status::INVALID_ARGUMENT;
        }
        if (m_calibrationMgr->getXYZDealiasData(m_modeDetailsCache.modeNumber,
                                                modeData) != Status::OK) {
            LOG(ERROR) << "No ToF intrinsics for mode "
                       << m_modeDetailsCache.modeNumber
                       << "; cannot use the RGBD calibration file";
            return Status::UNAVAILABLE;
        }
        std::memcpy(raw, &modeData.camera_intrinsics, kTofBytes);
        m_rgbdCalibBuf.assign(raw, raw + sizeof(raw));
        LOG(WARNING) << "RGBD calibration loaded from file " << path
                     << " instead of the chip (temporary override)";
#ifdef HAS_RGB_CAMERA
        if (m_rgbSensor) {
            const aditof::RGBSensorConfig rgbCfg = m_rgbSensor->getConfig();
            warnIfRGBPrincipalPointOff(raw, rgbCfg.width, rgbCfg.height);
        }
#endif
    }
    if (m_rgbdCalibBuf.size() != RecordingManager::RGBD_CALIBRATION_SIZE) {
        // Issue GET_RGBD_CALIBRATION_DATA (0x30) burst read.
        // MUST be called AFTER setMode() and BEFORE start() (STREAMON):
        //   - Before setMode: firmware needs a valid mode; failure leaves chip
        //     in burst mode, breaking all subsequent commands (errno=5).
        //   - During streaming: SWITCH_TO_BURST_MODE halts frame output.
        // raw[0] is sent to the chip as the command parameter.
        uint8_t raw[RecordingManager::RGBD_CALIBRATION_SIZE] = {};
        Status status = m_adsd3500Hardware->adsd3500_read_payload_cmd(
            ADSD3500_CMD_GET_RGBD_CALIBRATION, raw, sizeof(raw));
        if (status != Status::OK) {
            LOG(INFO) << "readRGBDCalibrationFromChip: chip not provisioned "
                         "with an RGBD calibration";
            return Status::UNAVAILABLE;
        }
        m_rgbdCalibBuf.assign(raw, raw + sizeof(raw));
        LOG(INFO) << "readRGBDCalibrationFromChip: 160 bytes read from chip";

        TofiXYZDealiasData modeData;
        if (m_calibrationMgr->getXYZDealiasData(m_modeDetailsCache.modeNumber,
                                                modeData) == Status::OK) {
            float tof[14];
            std::memcpy(tof, raw, sizeof(tof));
            warnIfToFIntrinsicsDiffer(tof, modeData.camera_intrinsics);
        }
#ifdef HAS_RGB_CAMERA
        if (m_rgbSensor) {
            const aditof::RGBSensorConfig rgbCfg = m_rgbSensor->getConfig();
            warnIfRGBPrincipalPointOff(raw, rgbCfg.width, rgbCfg.height);
        }
#endif
    }

    composeRGBDCalibration(data);
    return Status::OK;
}

aditof::Status CameraItof::getRGBDCalibration(aditof::RGBDCalibration &calib) {
    using namespace aditof;

    uint8_t data[RecordingManager::RGBD_CALIBRATION_SIZE];
    Status status = readRGBDCalibrationFromChip(data);
    if (status != Status::OK) {
        return status;
    }

    RGBDCoregistration coreg;
    status = coreg.loadCalibrationFrom160Bytes(data, sizeof(data));
    if (status != Status::OK) {
        return status;
    }
    calib = coreg.getCalibration();
    return Status::OK;
}

/**
 * @brief Saves the ADSD3500 CCB (Configuration Calibration Block) to a file.
 *
 * Reads the configuration calibration block from the ADSD3500 memory and saves
 * it to the specified file path for backup or analysis. Includes CRC validation
 * to ensure data integrity. Delegates to CalibrationManager.
 *
 * @param[in] filepath Path where the CCB file should be written.
 *
 * @return aditof::Status::OK if CCB saved successfully;
 *         aditof::Status::INVALID_ARGUMENT if filepath is empty;
 *         aditof::Status::GENERIC_ERROR if read fails after retries or CRC invalid.
 *
 * @note This function asserts that the camera is not in offline mode.
 * @note Includes automatic retry logic (NR_READADSD3500CCB attempts) for reliability.
 */
aditof::Status CameraItof::saveModuleCCB(const std::string &filepath) {
    assert(!m_isOffline);
    return m_calibrationMgr->saveCCBToFile(filepath);
}

/**
 * @brief Saves module configuration (CFG) to a file.
 *
 * Placeholder for future configuration file export functionality.
 * Currently not implemented.
 *
 * @param[in] filepath Path where the CFG file should be written.
 *
 * @return aditof::Status::UNAVAILABLE (not currently supported);
 *         aditof::Status::INVALID_ARGUMENT if filepath is empty.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::saveModuleCFG(const std::string &filepath) const {

    assert(!m_isOffline);

    if (filepath.empty()) {
        LOG(ERROR) << "File path where CFG should be written is empty.";
        return aditof::Status::INVALID_ARGUMENT;
    }

    LOG(ERROR) << "CFG files is unavailable";

    return aditof::Status::UNAVAILABLE;
}

/**
 * @brief Enables or disables XYZ coordinate computation.
 *
 * Controls whether XYZ (3D world coordinates) data is computed and included
 * in output frames. When disabled, only depth and AB data are provided.
 * This setting takes precedence over the INI parameter configuration.
 *
 * @param[in] enable True to enable XYZ computation; false to disable.
 *
 * @return aditof::Status::OK.
 *
 * @note Calling this function sets m_xyzSetViaApi to true, preventing INI
 *       parameters from overriding the user setting.
 */
aditof::Status CameraItof::enableXYZframe(bool enable) {
    m_xyzEnabled = enable;
    m_xyzSetViaApi = true;

    return aditof::Status::OK;
}

/**
 * @brief Placeholder for depth compute enable control.
 *
 * Currently not supported by the camera implementation.
 *
 * @param[in] enable Requested enable state (currently ignored).
 *
 * @return aditof::Status::UNAVAILABLE.
 */
aditof::Status CameraItof::enableDepthCompute(bool enable) {
    return aditof::Status::UNAVAILABLE;
}

/**
 * @brief Configures sensor mode details for online or offline operation.
 *
 * Delegates to SensorConfigHelper to handle bit depth configuration,
 * lens scatter compensation, and frame type enables.
 *
 * @note Updates m_depthEnabled, m_abEnabled, m_confEnabled, and m_xyzEnabled flags
 *       based on sensor configuration or recorded content in offline mode.
 */
void CameraItof::configureSensorModeDetails() {
    m_sensorConfigHelper->configureModeDetails(
        m_isOffline, m_modeDetailsCache, m_depthEnabled, m_abEnabled,
        m_confEnabled, m_xyzEnabled, m_xyzSetViaApi, m_depthBitsPerPixel,
        m_abBitsPerPixel, m_confBitsPerPixel);
}

/**
 * @brief Extracts an integer value from a JSON object.
 *
 * Looks up a key in the JSON object and retrieves its value as a string,
 * then converts it to an integer. Used for parsing depth computation configuration
 * parameters from JSON format.
 *
 * @param[in] config_json Pointer to JSON object to query
 * @param[in] key String key to look up in the JSON object
 *
 * @return Integer value if key found and string is valid, -1 otherwise
 *
 * @note Currently unused but retained for potential future use in JSON configuration parsing.
 */
/* // Not currently used, but leaving in case it is needed later.
static int16_t getValueFromJSON(json_object *config_json, std::string key) {
    int16_t value = -1;
    json_object *json_value = NULL;
    if (json_object_object_get_ex(config_json, key.c_str(), &json_value)) {
        if (json_object_is_type(json_value, json_type_string)) {
            const char *valuestring = json_object_get_string(json_value);
            if (valuestring != NULL) {
                value = atoi(valuestring);
            }
        }
    }
    return value;
}
*/

/**
 * @brief Retrieves depth processing parameters for all modes.
 *
 * Loads depth computation INI parameters from either a configuration file
 * (if provided during initialization) or from the sensor firmware defaults.
 * Populates the internal parameter map for all available modes.
 *
 * @return aditof::Status::OK on success.
 *
 * @note This function asserts that the camera is not in offline mode.
 * @note Creates m_depth_params_map_reset backup on first call.
 */
aditof::Status CameraItof::retrieveDepthProcessParams() {

    using namespace aditof;
    Status status = Status::OK;

    assert(!m_isOffline);

    if (m_initConfigFilePath == "") {

        for (const auto &mode : m_availableModes) {

            std::string iniArray;
            m_depthSensor->getIniParamsArrayForMode(mode, iniArray);

            std::map<std::string, std::string> paramsMap;
            UtilsIni::getKeyValuePairsFromString(iniArray, paramsMap);
            m_config->setDepthParamsForMode(mode, paramsMap);
        }
        separateAlgorithmParams();
        m_config->cacheDepthParams();
    } else {
        loadDepthParamsFromJsonFile(m_initConfigFilePath);
    }
    return status;
}

/**
 * @brief Resets all depth parameters to the original cached values.
 *
 * Restores the depth parameter map to the state captured during the first
 * call to retrieveDepthProcessParams(). Useful for reverting custom modifications.
 *
 * @return aditof::Status::OK if parameters reset successfully;
 *         aditof::Status::GENERIC_ERROR if no cached parameters available.
 */
aditof::Status CameraItof::resetDepthProcessParams() {
    return m_config->restoreCachedDepthParams();
}

aditof::Status CameraItof::setRotationEnabled(bool enable) {
    return m_depthSensor->setControl("enableRotation", enable ? "1" : "0");
}

/**
 * @brief Saves current depth parameters to a JSON configuration file.
 *
 * Delegates to CameraConfiguration for JSON serialization.
 *
 * @param[in] savePathFile Path where the JSON configuration file should be written.
 *
 * @return aditof::Status::OK if file saved successfully;
 *         aditof::Status::GENERIC_ERROR if file I/O fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status
CameraItof::saveDepthParamsToJsonFile(const std::string &savePathFile) {
    assert(!m_isOffline);
    return m_config->saveDepthParamsToJsonFile(savePathFile, m_rotationEnabled);
}

/**
 * @brief Loads depth parameters from a JSON configuration file.
 *
 * Parses a JSON configuration file and populates the depth parameter map with
 * mode-specific settings. Also extracts global settings (MIPI speed, deskew,
 * temp compensation, dynamic mode switching sequences, etc.).
 * Optionally loads parameters for a specific mode only.
 *
 * @param[in] pathFile Path to the JSON configuration file.
 * @param[in] mode_in_use If >= 0, only that mode's entry is refreshed and all
 *                         other already-loaded modes are preserved (call once
 *                         per mode to tune, e.g., both sides of a Dynamic Mode
 *                         Switching pair); if < 0, every mode in the file
 *                         replaces the whole map.
 *
 * @return aditof::Status::OK on successful parse;
 *         aditof::Status::OK (with partial data) if file malformed but parseable.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status
CameraItof::loadDepthParamsFromJsonFile(const std::string &pathFile,
                                        const int16_t mode_in_use) {
    assert(!m_isOffline);
    aditof::Status status =
        m_config->loadDepthParamsFromJsonFile(pathFile, mode_in_use);
    if (status == aditof::Status::OK) {
        separateAlgorithmParams();
        m_userJsonLoaded = true;
        LOG(INFO) << "User JSON config loaded, enableRotation overrides will "
                     "be respected";
    }
    return status;
}

/**
 * @brief Sets the FSYNC toggle mode (master vs. slave operation).
 *
 * Configures how the ADSD3500 handles the FSYNC signal for frame timing:
 * - Mode 0: FSYNC does not automatically toggle
 * - Mode 1: FSYNC automatically toggles at user-specified frame rate (master)
 * - Mode 2: FSYNC is driven by external source; pin acts as input (slave)
 *
 * @param[in] mode FSYNC toggle mode (0, 1, or 2).
 *
 * @return aditof::Status::OK if mode set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetToggleMode(int mode) {
    assert(!m_isOffline);

    aditof::Status status = m_adsd3500Ctrl->setToggleMode(mode);
    if (status != aditof::Status::OK) {
        return status;
    }

    if (mode == 2) {
        m_adsd3500_master = false;
    }

    return status;
}

/**
 * @brief Manually toggles the FSYNC signal (master mode only).
 *
 * Sends a command to toggle the FSYNC output. Only valid when ADSD3500 is
 * configured as the timing master (m_adsd3500_master = true).
 *
 * @return aditof::Status::OK if FSYNC toggled successfully;
 *         aditof::Status error codes if not master or sensor fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500ToggleFsync() {
    assert(!m_isOffline);

    if (!m_adsd3500_master) {
        LOG(ERROR) << "ADSD3500 not set as master - cannot toggle FSYNC";
        return aditof::Status::GENERIC_ERROR;
    }

    return m_adsd3500Ctrl->toggleFsync();
}

/**
 * @brief Retrieves ADSD3500 firmware version and Git commit hash.
 *
 * Reads the 44-byte firmware version structure from the ADSD3500 ROM,
 * extracting the version number (4 bytes) and Git hash (40 bytes).
 * Caches results in m_adsd3500FwGitHash and m_adsd3500FwVersionInt.
 *
 * @param[out] fwVersion Formatted version string (e.g., "X.Y.Z.W").
 * @param[out] fwHash 40-character Git commit hash string.
 *
 * @return aditof::Status::OK if version read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetFirmwareVersion(std::string &fwVersion,
                                                      std::string &fwHash) {
    using namespace aditof;
    Status status = Status::OK;

    assert(!m_isOffline);

    uint8_t fwData[44] = {0};
    fwData[0] = uint8_t(1);

    status = m_adsd3500Hardware->adsd3500_read_payload_cmd(0x05, fwData, 44);
    if (status != Status::OK) {
        LOG(INFO) << "Failed to retrieve fw version and git hash for "
                     "adsd3500!";
        return status;
    }

    std::string fwv;

    fwv = std::to_string(fwData[0]) + '.' + std::to_string(fwData[1]) + '.' +
          std::to_string(fwData[2]) + '.' + std::to_string(fwData[3]);

    m_adsd3500FwGitHash =
        std::make_pair(fwv, std::string((char *)(fwData + 4), 40));

    m_adsd3500FwVersionInt = 0;
    for (int i = 0; i < 4; i++) {
        m_adsd3500FwVersionInt = m_adsd3500FwVersionInt * 10 + fwData[i];
    }

    fwVersion = m_adsd3500FwGitHash.first;
    fwHash = m_adsd3500FwGitHash.second;

    return status;
}

/**
 * @brief Sets the AB (amplitude) invalidation threshold.
 *
 * Configures the minimum AB value below which depth pixels are marked invalid.
 * Prevents low-confidence measurements from being used.
 *
 * @param[in] threshold Threshold value (sensor-specific units).
 *
 * @return aditof::Status::OK if threshold set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetABinvalidationThreshold(int threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setABinvalidationThreshold(threshold);
}

/**
 * @brief Retrieves the current AB invalidation threshold.
 *
 * @param[out] threshold Current threshold value.
 *
 * @return aditof::Status::OK if threshold read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetABinvalidationThreshold(int &threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getABinvalidationThreshold(threshold);
}

/**
 * @brief Sets the confidence validity threshold.
 *
 * Configures the minimum confidence level required for depth pixels to be
 * considered valid. Lower confidence pixels are invalidated.
 *
 * @param[in] threshold Confidence threshold value.
 *
 * @return aditof::Status::OK if threshold set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetConfidenceThreshold(int threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setConfidenceThreshold(threshold);
}
/**
 * @brief Retrieves the current confidence threshold.
 *
 * @param[out] threshold Current threshold value.
 *
 * @return aditof::Status::OK if threshold read successfully;
 *         aditof::Status error codes if sensor read fails.
 */
aditof::Status CameraItof::adsd3500GetConfidenceThreshold(int &threshold) {
    if (m_isOffline) {
        return aditof::Status::OK;
    }
    return m_adsd3500Ctrl->getConfidenceThreshold(threshold);
}

/**
 * @brief Enables or disables the JBLF (Joint Bilateral Laplacian Filter).
 *
 * Controls whether bilateral filtering is applied to the depth map to reduce
 * noise while preserving depth edges.
 *
 * @param[in] enable True to enable JBLF; false to disable.
 *
 * @return aditof::Status::OK if state set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetJBLFfilterEnableState(bool enable) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setJBLFfilterEnableState(enable);
}
/**
 * @brief Retrieves the JBLF filter enable state.
 *
 * @param[out] enabled True if JBLF is enabled; false otherwise.
 *
 * @return aditof::Status::OK if state read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetJBLFfilterEnableState(bool &enabled) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getJBLFfilterEnableState(enabled);
}

/**
 * @brief Sets the JBLF filter kernel size.
 *
 * Configures the spatial window size for the bilateral filter. Larger sizes
 * increase smoothing but reduce edge definition.
 *
 * @param[in] size Filter kernel size (e.g., 3, 5, 7).
 *
 * @return aditof::Status::OK if size set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetJBLFfilterSize(int size) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setJBLFfilterSize(size);
}
/**
 * @brief Retrieves the current JBLF filter kernel size.
 *
 * @param[out] size Current filter kernel size.
 *
 * @return aditof::Status::OK if size read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetJBLFfilterSize(int &size) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getJBLFfilterSize(size);
}

/**
 * @brief Sets the minimum radial distance validity threshold.
 *
 * Configures the closest distance at which depth measurements are considered valid.
 * Pixels closer than this threshold are marked invalid (blind zone).
 *
 * @param[in] threshold Minimum radial distance threshold.
 *
 * @return aditof::Status::OK if threshold set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetRadialThresholdMin(int threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setRadialThresholdMin(threshold);
}
/**
 * @brief Retrieves the minimum radial distance threshold.
 *
 * @param[out] threshold Current minimum threshold value.
 *
 * @return aditof::Status::OK if threshold read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetRadialThresholdMin(int &threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getRadialThresholdMin(threshold);
}

/**
 * @brief Sets the maximum radial distance validity threshold.
 *
 * Configures the farthest distance at which depth measurements are considered valid.
 * Pixels farther than this threshold are marked invalid (range limit).
 *
 * @param[in] threshold Maximum radial distance threshold.
 *
 * @return aditof::Status::OK if threshold set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetRadialThresholdMax(int threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setRadialThresholdMax(threshold);
}

/**
 * @brief Retrieves the maximum radial distance threshold.
 *
 * @param[out] threshold Current maximum threshold value.
 *
 * @return aditof::Status::OK if threshold read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetRadialThresholdMax(int &threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getRadialThresholdMax(threshold);
}

/**
 * @brief Sets the MIPI camera serial interface output speed.
 *
 * Configures the data rate of the MIPI CSI-2 interface used to stream depth
 * frames to the host. Higher speeds support higher frame rates and resolutions.
 *
 * @param[in] speed MIPI output speed setting (device-specific encoding).
 *
 * @return aditof::Status::OK if speed set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetMIPIOutputSpeed(uint16_t speed) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setMIPIOutputSpeed(speed);
}

/**
 * @brief Enables or disables raw bypass mode on ADSD3500.
 *
 * Writes to register 0x0033 to control raw bypass mode. When enabled (0x0001),
 * the ISP outputs unprocessed raw Bayer sensor data instead of computing
 * depth/AB/confidence frames. When disabled (0x0000), standard depth computation
 * occurs.
 *
 * @param[in] enable true to enable raw bypass mode; false for standard depth mode.
 *
 * @return aditof::Status::OK if register write succeeds;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 * @note Register 0x0033 must be written before V4L2 driver configuration.
 */
aditof::Status CameraItof::adsd3500SetRawBypassMode(bool enable) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setRawBypassMode(enable);
}

/**
 * @brief Enables or disables hardware deskew on stream start.
 *
 * Configures whether the ADSD3500 applies image deskew correction when
 * streaming begins (useful for rolling shutter compensation).
 *
 * @param[in] value 1 to enable deskew; 0 to disable.
 *
 * @return aditof::Status::OK if value set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetEnableDeskewAtStreamOn(uint16_t value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setEnableDeskewAtStreamOn(value);
}

/**
 * @brief Retrieves the current MIPI output speed setting.
 *
 * @param[out] speed Current MIPI speed value.
 *
 * @return aditof::Status::OK if speed read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetMIPIOutputSpeed(uint16_t &speed) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getMIPIOutputSpeed(speed);
}

/**
 * @brief Retrieves the imager error status code.
 *
 * Reads the error register from the paired imager (ADTF3080, ADTF3066, ADSD3100, etc.)
 * to diagnose hardware issues.
 *
 * @param[out] errcode Error code from the imager.
 *
 * @return aditof::Status::OK if error code read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetImagerErrorCode(uint16_t &errcode) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getImagerErrorCode(errcode);
}

/**
 * @brief Sets the VCSEL laser pulse timing delay.
 *
 * Configures the delay between the modulation clock and VCSEL firing for
 * phase adjustment. Used for depth calibration and mode-specific optimization.
 *
 * @param[in] delay VCSEL timing delay value.
 *
 * @return aditof::Status::OK if delay set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetVCSELDelay(uint16_t delay) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setVCSELDelay(delay);
}

/**
 * @brief Retrieves the current VCSEL timing delay.
 *
 * @param[out] delay Current VCSEL delay value.
 *
 * @return aditof::Status::OK if delay read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetVCSELDelay(uint16_t &delay) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getVCSELDelay(delay);
}

/**
 * @brief Sets the JBLF maximum edge threshold.
 *
 * Configures the edge detection threshold for the bilateral filter.
 * Transitions exceeding this threshold are treated as edges and preserved.
 *
 * @param[in] threshold Maximum edge threshold value.
 *
 * @return aditof::Status::OK if threshold set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetJBLFMaxEdgeThreshold(uint16_t threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setJBLFMaxEdgeThreshold(threshold);
}

/**
 * @brief Sets the JBLF AB (amplitude) threshold for filtering.
 *
 * Configures the minimum amplitude required for a pixel to participate in
 * the bilateral filtering process.
 *
 * @param[in] threshold Minimum AB threshold for filtering.
 *
 * @return aditof::Status::OK if threshold set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetJBLFABThreshold(uint16_t threshold) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setJBLFABThreshold(threshold);
}

/**
 * @brief Sets the JBLF Gaussian smoothing parameter (sigma).
 *
 * Configures the standard deviation of the Gaussian kernel for spatial
 * weighting in the bilateral filter. Higher values increase smoothing range.
 *
 * @param[in] value Gaussian sigma parameter value.
 *
 * @return aditof::Status::OK if parameter set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetJBLFGaussianSigma(uint16_t value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setJBLFGaussianSigma(value);
}

/**
 * @brief Retrieves the JBLF Gaussian sigma parameter.
 *
 * @param[out] value Current Gaussian sigma value.
 *
 * @return aditof::Status::OK if parameter read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetJBLFGaussianSigma(uint16_t &value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getJBLFGaussianSigma(value);
}

/**
 * @brief Sets the JBLF exponential decay parameter.
 *
 * Configures the rate of spatial weighting decay in the bilateral filter.
 * Controls how quickly the filter influence drops with distance.
 *
 * @param[in] value Exponential decay parameter.
 *
 * @return aditof::Status::OK if parameter set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetJBLFExponentialTerm(uint16_t value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setJBLFExponentialTerm(value);
}

/**
 * @brief Retrieves the JBLF exponential decay parameter.
 *
 * @param[out] value Current exponential term value.
 *
 * @return aditof::Status::OK if parameter read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetJBLFExponentialTerm(uint16_t &value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getJBLFExponentialTerm(value);
}

/**
 * @brief Retrieves the current frame rate setting.
 *
 * Returns the frame rate in offline mode from cached parameters, or reads
 * from the ADSD3500 in online mode.
 *
 * @param[out] fps Current frame rate in frames per second.
 *
 * @return aditof::Status::OK if frame rate read successfully;
 *         aditof::Status error codes if sensor read fails.
 */
aditof::Status CameraItof::adsd3500GetFrameRate(uint16_t &fps) {
    if (m_isOffline) {
        fps = m_recordingMgr->getFrameRate();
        return aditof::Status::OK;
    }
    // The ADSD3500 rejects control access while DMS runs for fusion.
    if (m_fusionActive && !m_fusionSequence.empty() && m_cameraFps > 0) {
        fps = static_cast<uint16_t>(m_cameraFps);
        return aditof::Status::OK;
    }
    return m_adsd3500Ctrl->getFrameRate(fps);
}

/**
 * @brief Sets the camera frame rate.
 *
 * Configures the frame acquisition rate via the sensor control interface.
 * If fps is 0, defaults to 10 FPS with a warning.
 *
 * @param[in] fps Desired frame rate in frames per second.
 *
 * @return aditof::Status::OK if frame rate set successfully;
 *         aditof::Status error codes if sensor fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetFrameRate(uint16_t fps) {
    assert(!m_isOffline);

    // The ADSD3500 rejects control writes while DMS runs and won't re-enable
    // DMS after a pause, so rebuild fusion with the rate applied up front.
    if (m_fusionActive && m_fusionSequence.size() == 2) {
        m_fusionFps = fps;
        return setModeFusion(aditof::ModeFusionConfig(m_fusionConfig));
    }

    aditof::Status status = m_adsd3500Ctrl->setFrameRate(fps);
    if (status == aditof::Status::OK) {
        m_cameraFps = fps;
        LOG(INFO) << "Camera FPS set from parameter list at: " << m_cameraFps;
    }
    return status;
}

/**
 * @brief Enables or disables edge-based confidence adjustment.
 *
 * Controls whether the ISP adjusts confidence scores based on detected edges
 * to improve depth reliability at object boundaries.
 *
 * @param[in] value 1 to enable edge confidence; 0 to disable.
 *
 * @return aditof::Status::OK if value set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetEnableEdgeConfidence(uint16_t value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setEnableEdgeConfidence(value);
}

/**
 * @brief Retrieves the temperature compensation enable status.
 *
 * @param[out] value Temperature compensation status (0=disabled, 1=enabled).
 *
 * @return aditof::Status::OK if status read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status
CameraItof::adsd3500GetTemperatureCompensationStatus(uint16_t &value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getTemperatureCompensationStatus(value);
}

/**
 * @brief Enables or disables phase invalidation filtering.
 *
 * Controls whether the ISP marks pixels with invalid phase as invalid depth.
 * Helps prevent artifacts from poor signal-to-noise phases.
 *
 * @param[in] value 1 to enable phase invalidation; 0 to disable.
 *
 * @return aditof::Status::OK if value set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetEnablePhaseInvalidation(uint16_t value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setEnablePhaseInvalidation(value);
}

/**
 * @brief Enables or disables temperature compensation in the ADSD3500.
 *
 * Configures the ADSD3500 ISP to apply or disable temperature compensation
 * algorithms to account for thermal effects on sensor performance and depth accuracy.
 *
 * @param[in] value 1 to enable temperature compensation; 0 to disable.
 *
 * @return aditof::Status::OK if value set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 * @note Uses command 0x0021 to configure the temperature compensation setting.
 */
aditof::Status
CameraItof::adsd3500SetEnableTemperatureCompensation(uint16_t value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setEnableTemperatureCompensation(value);
}

/**
 * @brief Enables or disables metadata embedding in the AB frame.
 *
 * Controls whether the ADSD3500 embeds 128-byte metadata (frame info, status, etc.)
 * at the start of the AB (amplitude) frame data.
 *
 * @param[in] value 1 to enable metadata embedding; 0 to disable.
 *
 * @return aditof::Status::OK if value set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetEnableMetadatainAB(uint16_t value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setEnableMetadatainAB(value);
}

/**
 * @brief Retrieves the metadata embedding enable status.
 *
 * @param[out] value Metadata embedding status (0=disabled, 1=enabled).
 *
 * @return aditof::Status::OK if status read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetEnableMetadatainAB(uint16_t &value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getEnableMetadatainAB(value);
}

/**
 * @brief Writes a generic 16-bit register value to the ADSD3500.
 *
 * Generic register write interface for setting arbitrary ADSD3500 registers
 * not explicitly handled by dedicated functions.
 *
 * @param[in] reg Register address.
 * @param[in] value Value to write.
 *
 * @return aditof::Status::OK if register written successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500SetGenericTemplate(uint16_t reg,
                                                      uint16_t value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->setGenericTemplate(reg, value);
}

/**
 * @brief Reads a generic 16-bit register value from the ADSD3500.
 *
 * Generic register read interface for reading arbitrary ADSD3500 registers
 * not explicitly handled by dedicated functions.
 *
 * @param[in] reg Register address.
 * @param[out] value Register value to be populated.
 *
 * @return aditof::Status::OK if register read successfully;
 *         aditof::Status error codes if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetGenericTemplate(uint16_t reg,
                                                      uint16_t &value) {
    assert(!m_isOffline);
    return m_adsd3500Ctrl->getGenericTemplate(reg, value);
}

/**
 * @brief Disables or enables the CCBM (Calibration Calibration Block Manager).
 *
 * Controls whether the ADSD3500 applies stored calibration data to depth computation.
 *
 * @param[in] disable True to disable CCBM (bypass calibration); false to enable.
 *
 * @return aditof::Status::OK if control applied successfully;
 *         aditof::Status error codes if sensor fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500DisableCCBM(bool disable) {

    using namespace aditof;
    Status status = Status::OK;

    assert(!m_isOffline);

    status = m_depthSensor->setControl("disableCCBM", std::to_string(disable));

    return status;
}

/**
 * @brief Checks if CCBM (calibration support) is available in firmware.
 *
 * Queries the sensor for CCBM capability and translates the control value
 * to a boolean.
 *
 * @param[out] supported True if CCBM is supported; false otherwise.
 *
 * @return aditof::Status::OK if support status determined;
 *         aditof::Status::INVALID_ARGUMENT if control value is invalid.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500IsCCBMsupported(bool &supported) {

    aditof::Status status = aditof::Status::OK;

    assert(!m_isOffline);

    std::string availableCCMB;

    status = m_depthSensor->getControl("availableCCBM", availableCCMB);
    if (status == aditof::Status::OK) {
        if (availableCCMB == "1") {
            supported = true;
        } else if (availableCCMB == "0") {
            supported = false;
        } else {
            LOG(ERROR) << "Invalid value for control availableCCBM: "
                       << availableCCMB;
            return aditof::Status::INVALID_ARGUMENT;
        }
    }

    return status;
}

/**
 * @brief Reads ADSD3500 and imager error status.
 *
 * Queries the chip and imager status registers. Logs detailed error messages
 * if errors are detected, with error code translation based on imager type.
 *
 * @param[out] chipStatus ADSD3500 chip status code (0 or 41 = healthy).
 * @param[out] imagerStatus Imager-specific status code (interpretation depends on type).
 *
 * @return aditof::Status::OK if status read successfully;
 *         aditof::Status::GENERIC_ERROR if sensor communication fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetStatus(int &chipStatus,
                                             int &imagerStatus) {
    aditof::Status status = aditof::Status::OK;

    assert(!m_isOffline);

    status = m_adsd3500Hardware->adsd3500_get_status(chipStatus, imagerStatus);
    if (status != aditof::Status::OK) {
        LOG(ERROR) << "Failed to read chip/imager status!";
        return status;
    }

    if (chipStatus != 0 && chipStatus != 41) {
        LOG(ERROR) << "ADSD3500 error detected: "
                   << m_adsdErrors.GetStringADSD3500(chipStatus);

        if (chipStatus == m_adsdErrors.ADSD3500_STATUS_IMAGER_ERROR) {
            if (m_imagerType == aditof::ImagerType::ADSD3100) {
                LOG(ERROR) << "ADSD3100 imager error detected: "
                           << m_adsdErrors.GetStringADSD3100(imagerStatus);
            } else if (m_imagerType == aditof::ImagerType::ADSD3030) {
                LOG(ERROR) << "ADSD3030 imager error detected: "
                           << m_adsdErrors.GetStringADSD3030(imagerStatus);
            } else if (m_imagerType == aditof::ImagerType::ADTF3080) {
                LOG(ERROR) << "ADTF3080 imager error detected: "
                           << m_adsdErrors.GetStringADSD3080(imagerStatus);
            } else if (m_imagerType == aditof::ImagerType::ADTF3066) {
                LOG(ERROR) << "ADTF3066 imager error detected: "
                           << m_adsdErrors.GetStringADTF3066(imagerStatus);
            } else {
                LOG(ERROR) << "Imager error detected. Cannot be displayed "
                              "because imager type is unknown";
            }
        }
    } else {
        LOG(INFO) << "No chip/imager errors detected.";
    }

    return status;
}

/**
 * @brief Reads the current sensor temperature.
 *
 * Retrieves the temperature of the ADTF imager from the ADSD3500 sensor bridge.
 * Uses frame-rate-based timing delays to allow sensor settling.
 *
 * @param[out] tmpValue Temperature value (sensor-specific units).
 *
 * @return aditof::Status::OK if temperature read successfully;
 *         aditof::Status::GENERIC_ERROR if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetSensorTemperature(uint16_t &tmpValue) {
    assert(!m_isOffline);

    unsigned int usDelay = 0;
    if (m_cameraFps > 0) {
        usDelay =
            static_cast<unsigned int>((1 / (double)m_cameraFps) * 1000000);
    }

    aditof::Status status =
        m_adsd3500Ctrl->getSensorTemperature(tmpValue, usDelay);
    if (status != aditof::Status::OK) {
        LOG(ERROR) << "Can not read sensor temperature";
        return aditof::Status::GENERIC_ERROR;
    }
    return status;
}
/**
 * @brief Reads the current laser temperature.
 *
 * Retrieves the temperature of the VCSEL laser module from the ADSD3500 sensor bridge.
 * Uses frame-rate-based timing delays to allow sensor settling.
 *
 * @param[out] tmpValue Temperature value (sensor-specific units).
 *
 * @return aditof::Status::OK if temperature read successfully;
 *         aditof::Status::GENERIC_ERROR if sensor read fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::adsd3500GetLaserTemperature(uint16_t &tmpValue) {
    assert(!m_isOffline);

    unsigned int usDelay = 0;
    if (m_cameraFps > 0) {
        usDelay =
            static_cast<unsigned int>((1 / (double)m_cameraFps) * 1000000);
    }

    aditof::Status status =
        m_adsd3500Ctrl->getLaserTemperature(tmpValue, usDelay);
    if (status != aditof::Status::OK) {
        LOG(ERROR) << "Can not read laser temperature";
        return aditof::Status::GENERIC_ERROR;
    }
    return status;
}

/**
 * @brief Optionally updates a parameter in the depth parameters map.
 *
 * Helper function to conditionally update a single depth parameter in the
 * internal parameter map for the current mode.
 *
 * @param[in] update If false, function returns without action; if true, performs update.
 * @param[in] index Parameter name/key to update.
 * @param[in] value New value to store for the parameter.
 */
void CameraItof::UpdateDepthParamsMap(bool update, const char *index,
                                      std::string value) {

    if (update) {
        std::map<std::string, std::string> currentModeParams;
        if (m_config->getDepthParamsForMode(
                m_details.mode, currentModeParams) == aditof::Status::OK) {
            auto indexIt = currentModeParams.find(index);
            if (indexIt != currentModeParams.end()) {
                currentModeParams[index] = value;
                m_config->setDepthParamsForMode(m_details.mode,
                                                currentModeParams);
            }
        }
    }
}

/**
 * @brief Applies depth computation INI parameters to the ADSD3500.
 *
 * Delegates to DepthParameterMapper for table-driven parameter application.
 * Parameters are matched against known keys; missing parameters generate warnings.
 *
 * @param[in] iniKeyValPairs Map of parameter name-value pairs to apply.
 * @param[in] updateDepthMap If true, updates internal parameter cache;
 *                            if false, applies to hardware only.
 *
 * @return aditof::Status::OK (always, with per-parameter warnings on failures).
 *
 * @note This function asserts that the camera is not in offline mode.
 */
aditof::Status CameraItof::setDepthIniParams(
    const std::map<std::string, std::string> &iniKeyValPairs,
    bool updateDepthMap) {

    assert(!m_isOffline);

    return m_depthParamMapper->applyParameters(
        iniKeyValPairs, updateDepthMap,
        [this](bool update, const char *key, std::string value) {
            UpdateDepthParamsMap(update, key, value);
        });
}

/**
 * @brief Retrieves the imager type (sensor model) in use with ADSD3500.
 *
 * Returns the specific depth imager model paired with the ADSD3500 ISP.
 * Common imagers: ADSD3100, ADSD3030, ADTF3080, ADTF3066.
 *
 * @param[out] imagerType ImagerType enum value representing the sensor.
 *
 * @return aditof::Status::OK.
 */
aditof::Status CameraItof::getImagerType(aditof::ImagerType &imagerType) const {
    imagerType = m_imagerType;

    return aditof::Status::OK;
}

/**
 * @brief Enables or disables dynamic mode switching.
 *
 * Controls whether the ADSD3500 automatically switches between frame modes
 * according to a pre-configured sequence.
 *
 * @param[in] en True to enable dynamic mode switching; false to disable.
 *
 * @return aditof::Status::OK if mode set successfully;
 *         aditof::Status error codes if sensor write fails.
 *
 * @note This function asserts that the camera is not in offline mode.
 * @note Requires a switching sequence to be configured via adsds3500setDynamicModeSwitchingSequence().
 */
aditof::Status CameraItof::adsd3500setEnableDynamicModeSwitching(bool en) {

    using namespace aditof;

    assert(!m_isOffline);

    if (!en) {
        // Best-effort: revert the frame pipeline to the single active mode.
        // UNAVAILABLE just means the sensor doesn't support/need this hook.
        Status altStatus = m_depthSensor->disableDynamicModeSwitchingSupport();
        if (altStatus != Status::OK && altStatus != Status::UNAVAILABLE) {
            LOG(WARNING) << "Could not clear DMS alternate-mode pipeline "
                            "config";
        }
        m_dmsAlternateMode = 0xFF;

        if (m_fusionActive) {
            resetFusionState();
            m_config->setActiveAlgorithm(DepthAlgorithm::None);
            std::map<std::string, std::string> params;
            if (m_config->getDepthParamsForMode(m_details.mode, params) ==
                Status::OK) {
                params["modeFusionEnabled"] = "0";
                Status ctxStatus = initPrimaryDepthCompute(params);
                if (ctxStatus != Status::OK) {
                    LOG(ERROR) << "Could not rebuild depth compute for mode "
                               << (int)m_details.mode << " without fusion";
                    return ctxStatus;
                }
            }
        }
    }

    return m_adsd3500Ctrl->setEnableDynamicModeSwitching(en);
}

/**
 * @brief Configures the dynamic mode switching sequence.
 *
 * Programs the ADSD3500 to automatically cycle through a sequence of frame modes
 * with specified repetition counts. Supports up to 8 mode entries.
 *
 * @param[in] sequence Vector of (mode, repeat_count) pairs defining the switching sequence.
 *                     For example: [(mode0, 10), (mode2, 5)] repeats mode0 10 times,
 *                     then mode2 5 times, then loops back to mode0.
 *
 * @return aditof::Status::OK if sequence configured successfully;
 *         aditof::Status error codes if sensor write fails at any step.
 *
 * @note This function asserts that the camera is not in offline mode.
 * @note Maximum 8 entries per sequence; each mode/repeat value must fit in a
 *       nibble (0-15) per the ADSD3500 hardware protocol.
 */
aditof::Status CameraItof::adsds3500setDynamicModeSwitchingSequence(
    const std::vector<std::pair<uint8_t, uint8_t>> &sequence) {
    using namespace aditof;

    assert(!m_isOffline);

    // Track the configured alternate mode (if this is a two-entry A/B pair
    // starting from the currently active mode) so requestFrame() can tell a
    // genuinely corrupted embedded imagerMode from a correctly-alternating
    // one.
    m_dmsAlternateMode =
        (sequence.size() == 2 && sequence[0].first == m_details.mode)
            ? sequence[1].first
            : 0xFF;

    if (m_fusionRequested) {
        Status fusionStatus = configureModeFusion(sequence);
        if (fusionStatus != Status::OK) {
            return fusionStatus;
        }
    }

    Status status = m_adsd3500Ctrl->setDynamicModeSwitchingSequence(sequence);
    if (status != Status::OK && m_fusionActive) {
        m_depthSensor->disableDynamicModeSwitchingSupport();
        resetFusionState();
    }
    return status;
}

/**
 * @brief Validates a two-mode fusion pair and builds both compute contexts.
 *
 * Used for SrLr and for TwoLrFrames with two different LR modes. Works without
 * a JSON config: missing modes fall back to the built-in ini defaults, and
 * the fusion params are forced into both contexts only (the stored per-mode
 * params are left untouched). For SrLr, IsSRFrameFirst is 1 when the first
 * sequence entry is the SR mode, else 0; it is not set for TwoLrFrames, where
 * the first mode is frame A.
 *
 * @param[in] sequence Two-entry DMS sequence; the first entry is the active mode.
 *
 * @return Status::OK on success; Status::UNAVAILABLE if the sensor
 *         does not support fusion; Status::INVALID_ARGUMENT for an invalid
 *         pair; other errors if a compute context cannot be built.
 */
aditof::Status CameraItof::configureModeFusion(
    const std::vector<std::pair<uint8_t, uint8_t>> &sequence) {
    using namespace aditof;

    if (sequence.size() != 2 || sequence[0].first != m_details.mode) {
        LOG(ERROR) << "Mode fusion needs a 2-entry sequence starting with the "
                      "active mode "
                   << (int)m_details.mode;
        return Status::INVALID_ARGUMENT;
    }
    if (sequence[0].second != 1 || sequence[1].second != 1) {
        LOG(ERROR) << "Mode fusion needs each mode repeated exactly once";
        return Status::INVALID_ARGUMENT;
    }

    const uint8_t primaryMode = sequence[0].first;
    const uint8_t alternateMode = sequence[1].first;
    const bool twoLr = (m_fusionConfig.method == ModeFusionMethod::TwoLrFrames);
    const bool primaryIsLR = isLongRangeSensorMode(primaryMode);
    if (twoLr) {
        if (!primaryIsLR || !isLongRangeSensorMode(alternateMode)) {
            LOG(ERROR) << "Two-LR-frames fusion needs two Long Range modes; "
                          "got "
                       << (int)primaryMode << " and " << (int)alternateMode;
            return Status::INVALID_ARGUMENT;
        }
    } else {
        const uint8_t lrMode = primaryIsLR ? primaryMode : alternateMode;
        const uint8_t srMode = primaryIsLR ? alternateMode : primaryMode;
        if (!isLongRangeSensorMode(lrMode) || !isShortRangeSensorMode(srMode)) {
            LOG(ERROR) << "SR/LR fusion needs one Short Range and one Long "
                          "Range mode; got "
                       << (int)primaryMode << " and " << (int)alternateMode;
            return Status::INVALID_ARGUMENT;
        }
    }

    auto findMode = [this](uint8_t m) {
        return std::find_if(
            m_availableSensorModeDetails.begin(),
            m_availableSensorModeDetails.end(),
            [m](const DepthSensorModeDetails &d) { return d.modeNumber == m; });
    };
    auto primIt = findMode(primaryMode);
    auto altIt = findMode(alternateMode);
    if (primIt == m_availableSensorModeDetails.end() ||
        altIt == m_availableSensorModeDetails.end()) {
        LOG(ERROR) << "Mode fusion pair " << (int)primaryMode << "/"
                   << (int)alternateMode << " is not available on this camera";
        return Status::INVALID_ARGUMENT;
    }
    if (primIt->baseResolutionWidth != altIt->baseResolutionWidth ||
        primIt->baseResolutionHeight != altIt->baseResolutionHeight) {
        LOG(ERROR) << "Mode fusion needs modes of equal resolution";
        return Status::INVALID_ARGUMENT;
    }

    auto getParams = [this](uint8_t mode,
                            std::map<std::string, std::string> &outParams) {
        if (m_config->getDepthParamsForMode(mode, outParams) == Status::OK &&
            !outParams.empty()) {
            return true;
        }
        std::string iniArray;
        m_depthSensor->getIniParamsArrayForMode(mode, iniArray);
        UtilsIni::getKeyValuePairsFromString(iniArray, outParams);
        if (outParams.empty()) {
            LOG(ERROR) << "Could not obtain ini params for mode " << (int)mode;
            return false;
        }
        LOG(INFO) << "Mode " << (int)mode
                  << " not in config; using built-in ini defaults for fusion";
        return true;
    };

    std::map<std::string, std::string> primParams;
    std::map<std::string, std::string> altParams;
    if (!getParams(primaryMode, primParams) ||
        !getParams(alternateMode, altParams)) {
        return Status::GENERIC_ERROR;
    }

    // Both contexts must agree: the fused frame goes through the LR context
    // but is concatenated using the SR context's flag.
    const std::string srFirst = primaryIsLR ? "0" : "1";
    for (auto *params : {&primParams, &altParams}) {
        applyFusionParams(*params);
        if (!twoLr) {
            (*params)["IsSRFrameFirst"] = srFirst;
        }
    }

    LOG(INFO) << "Mode fusion (" << fusionMethodName(m_fusionConfig.method)
              << "): mode " << (int)primaryMode << " + mode "
              << (int)alternateMode
              << (twoLr ? "" : ", IsSRFrameFirst=" + srFirst);

    Status status = initPrimaryDepthCompute(primParams);
    if (status != Status::OK) {
        LOG(ERROR) << "Could not build fusion depth compute for mode "
                   << (int)primaryMode;
        return status;
    }

    std::string altIni;
    for (const auto &p : altParams) {
        altIni += p.first + "=" + p.second + "\n";
    }
    auto ispIt = altParams.find("depthComputeIspEnable");
    const bool altIsp = (ispIt != altParams.end() && ispIt->second == "1");
    if (altIsp) {
        TofiXYZDealiasData dealiasBuffer[10];
        for (int i = 0; i < 10; i++) {
            m_calibrationMgr->getXYZDealiasData(i, dealiasBuffer[i]);
        }
        status = m_depthSensor->enableDynamicModeSwitchingSupport(
            alternateMode, (uint8_t *)altIni.c_str(), altIni.size(),
            (uint8_t *)dealiasBuffer, sizeof(TofiXYZDealiasData) * 10, true,
            sequence[0].second, sequence[1].second);
    } else {
        const std::string &rawCCB = m_calibrationMgr->getRawCCBData();
        status = m_depthSensor->enableDynamicModeSwitchingSupport(
            alternateMode, (uint8_t *)altIni.c_str(), altIni.size(),
            (uint8_t *)rawCCB.c_str(), rawCCB.size(), false, sequence[0].second,
            sequence[1].second);
    }

    if (status != Status::OK) {
        LOG(ERROR) << "Could not prepare frame pipeline for fusion mode "
                   << (int)alternateMode;
        primParams["modeFusionEnabled"] = "0";
        initPrimaryDepthCompute(primParams);
        return status;
    }

    m_fusionActive = true;
    m_fusionSequence = sequence;
    logFusionParams(primaryMode, primParams, alternateMode, altParams);
    return Status::OK;
}

/**
 * @brief Starts mode fusion (use instead of setMode()).
 *
 * LrInvalidation, and TwoLrFrames with the same mode twice, set that mode
 * and rebuild its compute context with fusion enabled. SrLr, and TwoLrFrames
 * with two different modes, set both modes (the first mode last, so it leads
 * the sequence), enable metadata in AB, reapply the hardware configuration
 * cleared by the mode switch, enable Dynamic Mode Switching and program the
 * two-mode sequence with fusion-enabled compute contexts.
 *
 * @param[in] config Fusion method, modes and method parameters.
 *
 * @return Status::OK on success; Status::UNAVAILABLE in playback;
 *         Status::INVALID_ARGUMENT for invalid modes or
 *         parameters; other errors if a hardware or compute step fails.
 */
aditof::Status
CameraItof::setModeFusion(const aditof::ModeFusionConfig &config) {
    using namespace aditof;

    if (m_isOffline) {
        LOG(ERROR) << "Mode fusion is not available in playback";
        return Status::UNAVAILABLE;
    }
    if (!isDepthAlgorithmSupported(DepthAlgorithm::ModeFusion)) {
        LOG(ERROR) << "Mode fusion needs the mode fusion depth compute "
                      "library";
        return Status::UNAVAILABLE;
    }

    const uint8_t firstMode = config.firstMode;
    const uint8_t secondMode = config.secondMode;
    // Checked before any mode switch so a bad pair leaves the camera as is.
    if (config.method == ModeFusionMethod::LrInvalidation) {
        if (!isLongRangeSensorMode(firstMode) &&
            !isShortRangeSensorMode(firstMode)) {
            LOG(ERROR) << "LR invalidation fusion needs a Short Range or Long "
                          "Range mode; got "
                       << (int)firstMode;
            return Status::INVALID_ARGUMENT;
        }
    } else if (config.method == ModeFusionMethod::SrLr ||
               config.method == ModeFusionMethod::TwoLrFrames) {
        std::set<std::pair<uint8_t, std::string>> partners;
        Status partnerStatus =
            getModeFusionPartners(config.method, firstMode, partners);
        if (partnerStatus != Status::OK) {
            return partnerStatus;
        }
        bool validPair = false;
        std::string validModes;
        for (const auto &p : partners) {
            validPair |= (p.first == secondMode);
            validModes += "\n    " + std::to_string(p.first) + ": " + p.second;
        }
        if (!validPair) {
            LOG(ERROR) << "Mode " << (int)secondMode
                       << " cannot be fused with mode " << (int)firstMode
                       << " by " << fusionMethodName(config.method)
                       << ". Valid second modes:"
                       << (validModes.empty() ? " none" : validModes);
            return Status::INVALID_ARGUMENT;
        }
    } else {
        LOG(ERROR) << "Unknown mode fusion method " << (int)config.method;
        return Status::INVALID_ARGUMENT;
    }

    if (m_config->getActiveAlgorithm() == DepthAlgorithm::LensScatter) {
        // Only one of the two runs; the selected mode fusion wins.
        LOG(WARNING) << "Disabling lens scatter compensation for mode fusion";
        Status lsStatus = setLensScatterCompensation(false);
        if (lsStatus != Status::OK) {
            return lsStatus;
        }
    }

    m_fusionConfig = config;
    m_config->setActiveAlgorithm(DepthAlgorithm::ModeFusion);
    // One mode used twice needs no Dynamic Mode Switching.
    if (config.method == ModeFusionMethod::LrInvalidation ||
        firstMode == secondMode) {
        return startSingleModeFusion();
    }
    const uint8_t primaryMode = firstMode;

    // The fusion contexts are logged once in configureModeFusion().
    m_fusionSetupInProgress = true;
    Status status = setMode(secondMode);
    if (status == Status::OK) {
        status = setMode(primaryMode);
    }
    m_fusionSetupInProgress = false;
    if (status != Status::OK) {
        return status;
    }

    // Pairing reads the per-frame metadata embedded in AB.
    status = adsd3500SetEnableMetadatainAB(1);
    if (status != Status::OK) {
        LOG(ERROR) << "Could not enable metadata in AB for mode fusion";
        return status;
    }

    // setMode() applied the mode's ini fps; a rate requested while fused wins.
    if (m_fusionFps > 0) {
        status = m_adsd3500Ctrl->setFrameRate(m_fusionFps);
        if (status != Status::OK) {
            LOG(ERROR) << "Could not set frame rate " << m_fusionFps
                       << " for mode fusion";
            return status;
        }
        m_cameraFps = m_fusionFps;
        LOG(INFO) << "Mode fusion sensor FPS: " << m_cameraFps
                  << " (fused output: " << m_cameraFps / 2 << ")";
    }

    status = m_initManager->applyHardwareConfiguration();
    if (status != Status::OK) {
        LOG(ERROR) << "Could not reapply hardware configuration for mode "
                      "fusion";
        return status;
    }
    // Chip bus needs to settle after the mode-switch reset.
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    status = adsd3500setEnableDynamicModeSwitching(true);
    if (status != Status::OK) {
        LOG(ERROR) << "Could not enable Dynamic Mode Switching for mode fusion";
        return status;
    }

    m_fusionRequested = true;
    status = adsds3500setDynamicModeSwitchingSequence(
        {{primaryMode, 1}, {secondMode, 1}});
    m_fusionRequested = false;
    if (status != Status::OK) {
        LOG(ERROR) << "Could not program the mode fusion sequence";
        adsd3500setEnableDynamicModeSwitching(false);
        return status;
    }

    // Chip needs a moment to apply the sequence.
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    LOG(INFO) << "Mode fusion started (" << fusionMethodName(config.method)
              << "): mode " << (int)primaryMode << " + mode "
              << (int)secondMode;
    return Status::OK;
}

/**
 * @brief Starts fusion on the single mode in m_fusionConfig (no DMS).
 *
 * LrInvalidation fuses each frame on its own; TwoLrFrames with the same mode
 * twice has the frame pipeline pair successive frames (matched by the frame
 * number in the AB metadata). Method parameters come from the mode's depth
 * params; the LR invalidation ones are validated before the mode switch.
 *
 * @return Status::OK on success; Status::INVALID_ARGUMENT for invalid LR
 *         invalidation params; error status if the mode switch, a chip write
 *         or the compute context build fails.
 */
aditof::Status CameraItof::startSingleModeFusion() {
    using namespace aditof;

    const uint8_t mode = m_fusionConfig.firstMode;
    const bool twoLr = (m_fusionConfig.method == ModeFusionMethod::TwoLrFrames);

    std::map<std::string, std::string> params;
    if (m_config->getDepthParamsForMode(mode, params) != Status::OK) {
        LOG(ERROR) << "Could not obtain ini params for mode " << (int)mode;
        return Status::GENERIC_ERROR;
    }
    applyFusionParams(params);

    const bool edgeConfidence = (params["edgeConfidenceEnabled"] == "1");
    if (m_fusionConfig.method == ModeFusionMethod::LrInvalidation) {
        auto num = [&params](const char *key) {
            return std::atof(params[key].c_str());
        };
        const int type = static_cast<int>(num("lrInvalType"));
        if (type < 1 || type > 4) {
            LOG(ERROR) << "lrInvalType must be 1-4; got '"
                       << params["lrInvalType"] << "'";
            return Status::INVALID_ARGUMENT;
        }
        if (type == 4 && num("lrInvalRadialMin") >= num("lrInvalRadialMax")) {
            LOG(ERROR) << "lrInvalRadialMin must be below lrInvalRadialMax";
            return Status::INVALID_ARGUMENT;
        }
        if ((type == 2 || type == 3) && !edgeConfidence) {
            LOG(WARNING) << "lrInvalType " << type
                         << " uses edge confidence but edgeConfidenceEnabled "
                            "is 0";
        }
    }

    m_fusionSetupInProgress = true;
    Status status = setMode(mode);
    m_fusionSetupInProgress = false;
    if (status != Status::OK) {
        return status;
    }

    if (twoLr) {
        status = adsd3500SetEnableMetadatainAB(1);
        if (status != Status::OK) {
            LOG(ERROR) << "Could not enable metadata in AB for two-LR-frames "
                          "fusion";
            return status;
        }
    }

    if (edgeConfidence) {
        status = adsd3500SetEnableEdgeConfidence(1);
        if (status != Status::OK) {
            LOG(ERROR) << "Could not enable edge confidence for mode fusion";
            return status;
        }
    }

    status = initPrimaryDepthCompute(params);
    if (status != Status::OK) {
        LOG(ERROR) << "Could not build "
                   << fusionMethodName(m_fusionConfig.method)
                   << " depth compute for mode " << (int)mode;
        params["modeFusionEnabled"] = "0";
        initPrimaryDepthCompute(params);
        return status;
    }

    m_fusionActive = true;
    LOG(INFO) << "Using the following configuration parameters for mode "
              << (int)mode << " (" << fusionMethodName(m_fusionConfig.method)
              << ")";
    for (const auto &param : params) {
        LOG(INFO) << param.first << " : " << param.second;
    }
    LOG(INFO) << "Mode fusion started ("
              << fusionMethodName(m_fusionConfig.method) << "): mode "
              << (int)mode;
    return Status::OK;
}

/**
 * @brief Writes m_fusionConfig's method selection into params.
 *
 * The library dispatches lrInvalEnabled, then twoLRFramesFusionEnabled, then
 * srlrFusionEnabled, so exactly one of them is set to keep a stale config
 * value from overriding the requested method. Method parameters are left as
 * the user configured them.
 *
 * @param[in,out] params Ini key/value pairs of a fusion compute context.
 */
void CameraItof::applyFusionParams(
    std::map<std::string, std::string> &params) const {
    using aditof::ModeFusionMethod;

    const ModeFusionMethod method = m_fusionConfig.method;
    params["modeFusionEnabled"] = "1";
    params["srlrFusionEnabled"] =
        (method == ModeFusionMethod::SrLr) ? "1" : "0";
    params["lrInvalEnabled"] =
        (method == ModeFusionMethod::LrInvalidation) ? "1" : "0";
    params["twoLRFramesFusionEnabled"] =
        (method == ModeFusionMethod::TwoLrFrames) ? "1" : "0";
}

void CameraItof::resetFusionState() {
    m_fusionActive = false;
    m_fusionSequence.clear();
}

aditof::Status CameraItof::setLensScatterCompensation(bool enable) {
    using namespace aditof;

    if (m_isOffline) {
        LOG(ERROR) << "Lens scatter compensation is not available in playback";
        return Status::UNAVAILABLE;
    }
    if (enable && !isDepthAlgorithmSupported(DepthAlgorithm::LensScatter)) {
        LOG(ERROR) << "Lens scatter compensation needs a depth compute "
                      "library with lens scatter (NEON or CUDA)";
        return Status::UNAVAILABLE;
    }
    if (!enable && !isDepthAlgorithmSupported(DepthAlgorithm::None)) {
        LOG(ERROR) << "The lens scatter depth compute library only runs lens "
                      "scatter compensation";
        return Status::UNAVAILABLE;
    }

    // The mode depth params select it (the lens scatter params of each mode
    // join the standard ones), then setMode() switches raw bypass and builds
    // the host compute.
    if (enable) {
        m_config->setActiveAlgorithm(DepthAlgorithm::LensScatter);
    } else if (m_config->getActiveAlgorithm() == DepthAlgorithm::LensScatter) {
        m_config->setActiveAlgorithm(DepthAlgorithm::None);
    }

    // As in initialize(): the CCB is read after the depth parameters.
    if (enable && m_calibrationMgr->getRawCCBData().empty()) {
        // The chip read drops frames while streaming; setMode() stops anyway.
        if (m_devStreaming) {
            Status status = stop();
            if (status != Status::OK) {
                return status;
            }
        }
        Status status = m_initManager->loadCCBDataIfNeeded(m_availableModes);
        if (status != Status::OK || m_calibrationMgr->getRawCCBData().empty()) {
            LOG(ERROR) << "Could not read the CCB for lens scatter "
                          "compensation";
            return (status != Status::OK) ? status : Status::GENERIC_ERROR;
        }
    }

    LOG(INFO) << "Lens scatter compensation "
              << (enable ? "enabled" : "disabled")
              << ", applied at the next setMode()";
    return Status::OK;
}

aditof::Status
CameraItof::setLensScatterBackend(aditof::LensScatterBackend backend) {
    using namespace aditof;

    if (m_isOffline) {
        LOG(ERROR) << "Lens scatter compensation is not available in playback";
        return Status::UNAVAILABLE;
    }
    Status status = depth_compute_library::setLensScatterBackend(backend);
    if (status != Status::OK) {
        LOG(ERROR) << "Lens scatter backend " << lensScatterBackendName(backend)
                   << " is not available";
        return status;
    }
    LOG(INFO) << "Lens scatter backend " << lensScatterBackendName(backend)
              << ", applied at the next setMode()";
    return Status::OK;
}

aditof::Status CameraItof::getLensScatterBackends(
    std::vector<aditof::LensScatterBackend> &backends) const {
    if (m_isOffline) {
        backends.clear();
        return aditof::Status::UNAVAILABLE;
    }
    backends = aditof::depth_compute_library::lensScatterBackends();
    return aditof::Status::OK;
}

aditof::Status
CameraItof::getLensScatterBackend(aditof::LensScatterBackend &backend) const {
    backend = m_isOffline ? aditof::LensScatterBackend::Auto
                          : aditof::depth_compute_library::lensScatterBackend();
    return backend == aditof::LensScatterBackend::Auto
               ? aditof::Status::UNAVAILABLE
               : aditof::Status::OK;
}

aditof::Status CameraItof::getDepthAlgorithmParams(
    aditof::DepthAlgorithm algorithm, uint16_t mode,
    std::map<std::string, std::string> &params) {
    if (algorithm == aditof::DepthAlgorithm::None) {
        return m_config->getStandardParamsForMode(mode, params);
    }
    return m_config->getAlgorithmParamsForMode(algorithm, mode, params);
}

aditof::Status CameraItof::setRgbRotate180(bool enable) {
    using namespace aditof;

    if (m_isOffline) {
        LOG(ERROR) << "RGB rotation is not available in playback";
        return Status::UNAVAILABLE;
    }
    if (m_availableSensorModeDetails.empty()) {
        LOG(ERROR) << "Call setRgbRotate180() after initialize()";
        return Status::UNAVAILABLE;
    }

    const std::string value = enable ? "1" : "0";
    for (const auto &details : m_availableSensorModeDetails) {
        std::map<std::string, std::string> standard;
        if (m_config->getStandardParamsForMode(details.modeNumber, standard) !=
            Status::OK) {
            continue;
        }
        standard["rgbRotate180"] = value;
        m_config->setStandardParamsForMode(details.modeNumber, standard);
    }

    LOG(INFO) << "RGB 180 degree rotation " << (enable ? "enabled" : "disabled")
              << ", applied at the next setMode()";
    return Status::OK;
}

aditof::Status CameraItof::getSupportedDepthAlgorithms(
    std::vector<aditof::DepthAlgorithm> &algorithms) const {
    using aditof::DepthAlgorithm;
    algorithms.clear();
    for (DepthAlgorithm algorithm :
         {DepthAlgorithm::None, DepthAlgorithm::ModeFusion,
          DepthAlgorithm::LensScatter}) {
        if (isDepthAlgorithmSupported(algorithm)) {
            algorithms.push_back(algorithm);
        }
    }
    return aditof::Status::OK;
}

bool CameraItof::isDepthAlgorithmSupported(
    aditof::DepthAlgorithm algorithm) const {
    if (m_isOffline) {
        return algorithm == aditof::DepthAlgorithm::None;
    }
    return aditof::depth_compute_library::supports(algorithm);
}

void CameraItof::separateAlgorithmParams() {
    using namespace aditof;

    int fullWidth = 0;
    for (const auto &details : m_availableSensorModeDetails) {
        fullWidth = std::max(fullWidth, details.baseResolutionWidth);
    }

    for (const auto &details : m_availableSensorModeDetails) {
        const uint8_t mode = details.modeNumber;
        const bool binned = details.baseResolutionWidth * 2 <= fullWidth;
        std::map<std::string, std::string> standard;
        if (m_config->getStandardParamsForMode(mode, standard) != Status::OK) {
            continue;
        }

        // Older configs keep the algorithm params among the standard ones;
        // params from a config section win over them, defaults fill the rest.
        std::map<std::string, std::string> fusion;
        m_config->getAlgorithmParamsForMode(DepthAlgorithm::ModeFusion, mode,
                                            fusion);
        for (const auto &param : modeFusionDefaults) {
            auto it = standard.find(param.first);
            if (it != standard.end()) {
                fusion.emplace(it->first, it->second);
                standard.erase(it);
            }
            fusion.emplace(param.first, param.second);
        }

        std::map<std::string, std::string> lensScatter;
        m_config->getAlgorithmParamsForMode(DepthAlgorithm::LensScatter, mode,
                                            lensScatter);
        auto lsIt = standard.find("lensScatterCompensationEnabled");
        const bool lensScatterConfig =
            (lsIt != standard.end() && lsIt->second == "1");
        // The mode's built-in params tell lens scatter-only keys apart.
        std::map<std::string, std::string> defaults;
        std::string iniArray;
        m_depthSensor->getIniParamsArrayForMode(mode, iniArray);
        UtilsIni::getKeyValuePairsFromString(iniArray, defaults);
        for (const auto &param : lensScatterDefaults) {
            auto defaultIt = defaults.find(param.first);
            const bool lensScatterOnly =
                (defaultIt == defaults.end() ||
                 param.first == "lensScatterCompensationEnabled");
            auto it = standard.find(param.first);
            // The standard "0" is not the lens scatter switch.
            if (it != standard.end() &&
                (lensScatterOnly || lensScatterConfig) &&
                param.first != "lensScatterCompensationEnabled") {
                lensScatter.emplace(it->first, it->second);
            }
            if (lensScatterOnly) {
                standard.erase(param.first);
            } else if (lensScatterConfig) {
                // An old lens scatter config overwrote the standard value.
                standard[param.first] = defaultIt->second;
            }
            auto binnedIt = lensScatterBinnedDefaults.find(param.first);
            lensScatter.emplace(
                param.first,
                (binned && binnedIt != lensScatterBinnedDefaults.end())
                    ? binnedIt->second
                    : param.second);
        }
        standard.erase("lensScatterCompensationEnabled");

        m_config->setStandardParamsForMode(mode, standard);
        if (!details.isPCM) {
            m_config->setAlgorithmParamsForMode(DepthAlgorithm::ModeFusion,
                                                mode, fusion);
            m_config->setAlgorithmParamsForMode(DepthAlgorithm::LensScatter,
                                                mode, lensScatter);
        }
    }
}

bool CameraItof::isShortRangeSensorMode(uint8_t mode) const {
    for (const auto &d : m_availableSensorModeDetails) {
        if (d.modeNumber == mode) {
            return !d.isPCM && aditof::isShortRangeMode(m_imagerType, mode,
                                                        d.numberOfFrequencies,
                                                        d.processModeFlag);
        }
    }
    return false;
}

bool CameraItof::isLongRangeSensorMode(uint8_t mode) const {
    for (const auto &d : m_availableSensorModeDetails) {
        if (d.modeNumber == mode) {
            return !d.isPCM && aditof::isLongRangeMode(m_imagerType, mode,
                                                       d.numberOfFrequencies,
                                                       d.processModeFlag);
        }
    }
    return false;
}

/**
 * @brief Builds the active mode's depth-compute context from ini params.
 *
 * @param[in] params Ini key/value pairs for the active mode.
 *
 * @return Status::OK on success; error status if the context cannot be built.
 */
aditof::Status CameraItof::initPrimaryDepthCompute(
    const std::map<std::string, std::string> &params) {
    using namespace aditof;

    // The active algorithm decides which depth compute library builds it.
    Status libraryStatus =
        depth_compute_library::select(m_config->getActiveAlgorithm());
    if (libraryStatus != Status::OK) {
        LOG(ERROR) << "No depth compute library for the selected depth "
                      "algorithm";
        return libraryStatus;
    }

    std::map<std::string, std::string> computeParams = params;
    if (m_config->getActiveAlgorithm() == DepthAlgorithm::LensScatter) {
        const LensScatterBackend backend =
            depth_compute_library::lensScatterBackend();
        LOG(INFO) << "Lens scatter compensation on "
                  << lensScatterBackendName(backend);
        if (backend == LensScatterBackend::Neon) {
            // The NEON lens scatter fails to initialize otherwise (5x5 JBLF).
            computeParams["jblfApplyFlag"] = "1";
            computeParams["jblfWindowSize"] = "5";
        }
    }

    std::string s;
    for (const auto &param : computeParams) {
        s += param.first + "=" + param.second + "\n";
    }

    auto ispIt = computeParams.find("depthComputeIspEnable");
    const bool ispEnabled =
        (ispIt != computeParams.end() && ispIt->second == "1");

    if (ispEnabled) {
        LOG(INFO) << "Initializing depth compute with ISP (parsed dealias "
                     "data)";
        TofiXYZDealiasData dealiasBuffer[10];
        for (int i = 0; i < 10; i++) {
            m_calibrationMgr->getXYZDealiasData(i, dealiasBuffer[i]);
        }
        return m_depthSensor->initTargetDepthCompute(
            (uint8_t *)s.c_str(), s.size(), (uint8_t *)dealiasBuffer,
            sizeof(TofiXYZDealiasData) * 10);
    }

    LOG(INFO) << "Initializing depth compute without ISP (raw CCB data)";
    const std::string &rawCCB = m_calibrationMgr->getRawCCBData();
    if (rawCCB.empty()) {
        LOG(ERROR) << "Raw CCB data not available for non-ISP mode!";
        return Status::GENERIC_ERROR;
    }
    Status status = m_depthSensor->initTargetDepthCompute(
        (uint8_t *)s.c_str(), s.size(), (uint8_t *)rawCCB.c_str(),
        rawCCB.size());
    if (status != Status::OK &&
        m_config->getActiveAlgorithm() == DepthAlgorithm::LensScatter &&
        depth_compute_library::lensScatterBackend() ==
            LensScatterBackend::Cuda &&
        depth_compute_library::fallBackFromCuda()) {
        LOG(WARNING) << "CUDA lens scatter failed to initialize, falling "
                        "back to NEON";
        return initPrimaryDepthCompute(params);
    }
    return status;
}

aditof::Status
CameraItof::getModeFusion(aditof::ModeFusionConfig &config) const {
    config = m_fusionConfig;
    if (!m_fusionActive) {
        config.method = aditof::ModeFusionMethod::None;
    }
    return aditof::Status::OK;
}

aditof::Status CameraItof::getModeFusionPartners(
    aditof::ModeFusionMethod method, uint8_t mode,
    std::set<std::pair<uint8_t, std::string>> &partners) const {
    using namespace aditof;

    partners.clear();
    if (m_isOffline) {
        return Status::UNAVAILABLE;
    }
    if (method == ModeFusionMethod::None) {
        return Status::INVALID_ARGUMENT;
    }
    auto modeIt = std::find_if(m_availableSensorModeDetails.begin(),
                               m_availableSensorModeDetails.end(),
                               [mode](const DepthSensorModeDetails &d) {
                                   return d.modeNumber == mode;
                               });
    if (modeIt == m_availableSensorModeDetails.end()) {
        LOG(ERROR) << "Mode " << (int)mode
                   << " is not available on this camera";
        return Status::INVALID_ARGUMENT;
    }
    if (method == ModeFusionMethod::LrInvalidation) {
        return Status::OK;
    }

    const bool modeIsLR = isLongRangeSensorMode(mode);
    const bool modeIsSR = isShortRangeSensorMode(mode);
    for (const auto &d : m_availableSensorModeDetails) {
        if (d.baseResolutionWidth != modeIt->baseResolutionWidth ||
            d.baseResolutionHeight != modeIt->baseResolutionHeight) {
            continue;
        }
        const bool isLR = isLongRangeSensorMode(d.modeNumber);
        const bool isSR = isShortRangeSensorMode(d.modeNumber);
        const bool partner =
            (method == ModeFusionMethod::SrLr)
                ? ((modeIsSR && isLR) || (modeIsLR && isSR))
                : (method == ModeFusionMethod::TwoLrFrames && modeIsLR && isLR);
        if (partner) {
            partners.emplace(d.modeNumber,
                             std::to_string(d.baseResolutionWidth) + "x" +
                                 std::to_string(d.baseResolutionHeight) +
                                 (isLR ? " Long Range" : " Short Range"));
        }
    }
    return Status::OK;
}

void CameraItof::normalizeABBuffer(uint16_t * /*abBuffer*/,
                                   uint16_t /*abWidth*/, uint16_t /*abHeight*/,
                                   bool /*advanceScaling*/,
                                   bool /*useLogScaling*/) {
    // Normalization is performed in the viewer layer; not implemented in SDK core.
}

aditof::Status CameraItof::normalizeABFrame(aditof::Frame * /*frame*/,
                                            bool /*advanceScaling*/,
                                            bool /*useLogScaling*/) {
    // Normalization is performed in the viewer layer; not implemented in SDK core.
    return aditof::Status::UNAVAILABLE;
}

aditof::Status
CameraItof::setSensorConfiguration(const std::string & /*sensorConf*/) {
    // Configuration table selection is handled via JSON config; not a runtime API.
    return aditof::Status::UNAVAILABLE;
}
