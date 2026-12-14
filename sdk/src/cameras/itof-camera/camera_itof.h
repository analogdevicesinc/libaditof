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
#ifndef CAMERA_ITOF_H
#define CAMERA_ITOF_H

#include "helpers/sensor_config_helper.h"
#include "managers/adsd3500_controller.h"
#include "managers/calibration_manager.h"
#include "managers/camera_configuration.h"
#include "managers/camera_frame_acquisition_manager.h"
#include "managers/camera_initialization_manager.h"
#include "managers/recording_manager.h"
#include "managers/rgbd_fusion_manager.h"
#include "tofi/tofi_compute.h"
#include "tofi/tofi_config.h"
#include "tofi/tofi_util.h"
#include <aditof/adsd_errs.h>
#include <aditof/camera.h>
#include <aditof/depth_sensor_interface.h>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <unordered_map>

#ifdef HAS_RGB_CAMERA
#include <aditof/ar0234_sensor.h>
#include <memory>

class BufferProcessor;
#endif

#define NR_READADSD3500CCB 3

// XYZ table rotation utility function
// Rotates X, Y, Z lookup tables 90° (clockwise, or counter-clockwise if ccw)
void rotateXYZTables(const float **p_x_table, const float **p_y_table,
                     const float **p_z_table, uint32_t width, uint32_t height,
                     bool ccw = false);

namespace aditof {
class Adsd3500Controller;
class CalibrationManager;
class CameraConfiguration;
class CameraFrameAcquisitionManager;
class CameraInitializationManager;
class DepthParameterMapper; // Forward declaration to break circular dependency
class RecordingManager;
class SensorConfigHelper;
} // namespace aditof

class CameraItof : public aditof::Camera {
  public:
    CameraItof(std::shared_ptr<aditof::DepthSensorInterface> depthSensor,
               const std::string &ubootVersion,
               const std::string &kernelVersion,
               const std::string &sdCardImageVersion,
               const std::string &netLinkTest);
    ~CameraItof();

  public: // implements Camera
    aditof::Status initialize(const std::string &configFilepath = {}) override;
    aditof::Status start() override;
    aditof::Status stop() override;
    aditof::Status setMode(const uint8_t &mode) override;
    aditof::Status
    getAvailableModes(std::vector<uint8_t> &availableModes) const override;
    aditof::Status requestFrame(aditof::Frame *frame,
                                uint32_t index = 0) override;
    aditof::Status getDetails(aditof::CameraDetails &details) const override;
    aditof::Status
    getAvailableControls(std::vector<std::string> &controls) const override;
    aditof::Status setControl(const std::string &control,
                              const std::string &value) override;
    aditof::Status getControl(const std::string &control,
                              std::string &value) const override;
    std::shared_ptr<aditof::DepthSensorInterface> getSensor() override;
    aditof::Status enableXYZframe(bool enable) override;
    aditof::Status saveModuleCFG(const std::string &filepath) const override;
    aditof::Status saveModuleCCB(const std::string &filepath) override;
    aditof::Status enableDepthCompute(bool enable) override;
    aditof::Status adsd3500SetToggleMode(int mode) override;
    aditof::Status adsd3500ToggleFsync() override;
    aditof::Status adsd3500SetABinvalidationThreshold(int threshold) override;
    aditof::Status adsd3500GetABinvalidationThreshold(int &threshold) override;
    aditof::Status adsd3500SetConfidenceThreshold(int threshold) override;
    aditof::Status adsd3500GetConfidenceThreshold(int &threshold) override;
    aditof::Status adsd3500SetJBLFfilterEnableState(bool enable) override;
    aditof::Status adsd3500GetJBLFfilterEnableState(bool &enabled) override;
    aditof::Status adsd3500SetJBLFfilterSize(int size) override;
    aditof::Status adsd3500GetJBLFfilterSize(int &size) override;
    aditof::Status adsd3500SetRadialThresholdMin(int threshold) override;
    aditof::Status adsd3500GetRadialThresholdMin(int &threshold) override;
    aditof::Status adsd3500SetRadialThresholdMax(int threshold) override;
    aditof::Status adsd3500GetRadialThresholdMax(int &threshold) override;
    aditof::Status adsd3500GetSensorTemperature(uint16_t &tmpValue) override;
    aditof::Status adsd3500GetLaserTemperature(uint16_t &tmpValue) override;
    aditof::Status adsd3500GetFirmwareVersion(std::string &fwVersion,
                                              std::string &fwHash) override;
    aditof::Status adsd3500SetMIPIOutputSpeed(uint16_t speed) override;
    aditof::Status adsd3500GetMIPIOutputSpeed(uint16_t &speed) override;
    aditof::Status adsd3500SetRawBypassMode(bool enable);
    aditof::Status adsd3500SetEnableDeskewAtStreamOn(uint16_t value) override;
    aditof::Status adsd3500GetImagerErrorCode(uint16_t &errcode) override;
    aditof::Status adsd3500SetVCSELDelay(uint16_t delay) override;
    aditof::Status adsd3500GetVCSELDelay(uint16_t &delay) override;
    aditof::Status adsd3500SetJBLFMaxEdgeThreshold(uint16_t threshold) override;
    aditof::Status adsd3500SetJBLFABThreshold(uint16_t threshold) override;
    aditof::Status adsd3500SetJBLFGaussianSigma(uint16_t value) override;
    aditof::Status adsd3500GetJBLFGaussianSigma(uint16_t &value) override;
    aditof::Status adsd3500SetJBLFExponentialTerm(uint16_t value) override;
    aditof::Status adsd3500GetJBLFExponentialTerm(uint16_t &value) override;
    aditof::Status adsd3500GetFrameRate(uint16_t &fps) override;
    aditof::Status adsd3500SetFrameRate(uint16_t fps) override;
    aditof::Status adsd3500SetEnableEdgeConfidence(uint16_t value) override;
    aditof::Status
    adsd3500GetTemperatureCompensationStatus(uint16_t &value) override;
    aditof::Status adsd3500SetEnablePhaseInvalidation(uint16_t value) override;
    aditof::Status
    adsd3500SetEnableTemperatureCompensation(uint16_t value) override;
    aditof::Status adsd3500SetEnableMetadatainAB(uint16_t value) override;
    aditof::Status adsd3500GetEnableMetadatainAB(uint16_t &value) override;
    aditof::Status adsd3500SetGenericTemplate(uint16_t reg,
                                              uint16_t value) override;
    aditof::Status adsd3500GetGenericTemplate(uint16_t reg,
                                              uint16_t &value) override;
    aditof::Status adsd3500GetStatus(int &chipStatus,
                                     int &imagerStatus) override;
    aditof::Status adsd3500DisableCCBM(bool disable) override;
    aditof::Status adsd3500IsCCBMsupported(bool &supported) override;
    aditof::Status adsd3500setEnableDynamicModeSwitching(bool en) override;
    aditof::Status adsds3500setDynamicModeSwitchingSequence(
        const std::vector<std::pair<uint8_t, uint8_t>> &sequence) override;
    aditof::Status
    setModeFusion(const aditof::ModeFusionConfig &config) override;
    aditof::Status
    getModeFusion(aditof::ModeFusionConfig &config) const override;
    aditof::Status getModeFusionPartners(
        aditof::ModeFusionMethod method, uint8_t mode,
        std::set<std::pair<uint8_t, std::string>> &partners) const override;
    aditof::Status setLensScatterCompensation(bool enable) override;
    aditof::Status
    setLensScatterBackend(aditof::LensScatterBackend backend) override;
    aditof::Status getLensScatterBackends(
        std::vector<aditof::LensScatterBackend> &backends) const override;
    aditof::Status
    getLensScatterBackend(aditof::LensScatterBackend &backend) const override;
    aditof::Status setRgbRotate180(bool enable) override;
    aditof::Status getDepthAlgorithmParams(
        aditof::DepthAlgorithm algorithm, uint16_t mode,
        std::map<std::string, std::string> &params) override;
    aditof::Status getSupportedDepthAlgorithms(
        std::vector<aditof::DepthAlgorithm> &algorithms) const override;
    aditof::Status readSerialNumber(std::string &serialNumber,
                                    bool useCacheValue = false) override;
    aditof::Status getImagerType(aditof::ImagerType &imagerType) const override;
    aditof::Status adsd3500ResetIniParamsForMode(const uint16_t mode) override;
    aditof::Status
    saveDepthParamsToJsonFile(const std::string &savePathFile) override;

    aditof::Status
    loadDepthParamsFromJsonFile(const std::string &pathFile,
                                const int16_t mode_in_use = -1) override;

    aditof::Status
    getFrameProcessParams(std::map<std::string, std::string> &params) override;
    aditof::Status
    setFrameProcessParams(std::map<std::string, std::string> &params,
                          int32_t mode);

    aditof::Status
    getDepthParamtersMap(uint16_t mode,
                         std::map<std::string, std::string> &params) override;

  public:
    /**
     * @brief Set RGB sensor detection information from enumeration
     * @param[in] devicePath - Path to RGB device (e.g., "/dev/video0")
     * @param[in] isDetected - Whether RGB hardware was detected
     */
    void setRGBSensorInfo(const std::string &devicePath, bool isDetected);

  private:
    /**
     * Configure the sensor with various settings that affect the frame type.
     */
    void configureSensorModeDetails();

    /**
     * Reads the depth process parameters from camera
     */
    aditof::Status retrieveDepthProcessParams();

    aditof::Status resetDepthProcessParams();

    /**
     * @brief Enable or disable 90-degree clockwise rotation for VGA frames.
     * Takes effect immediately and also overrides the JSON config for subsequent setMode() calls.
     * @param[in] enable - true to enable rotation, false to disable
     * @return Status
     */
    aditof::Status setRotationEnabled(bool enable) override;
    aditof::Status readRGBDCalibrationFromChip(uint8_t data[160]) override;
    aditof::Status getRGBDCalibration(aditof::RGBDCalibration &calib) override;
    // m_rgbdCalibBuf with the ToF intrinsics set for the active mode.
    void composeRGBDCalibration(uint8_t data[160]) const;

    /**
     * Configure ADSD3500 with ini parameters
     * @param[in] iniKeyValPairs - ini parameteres to use
    */
    aditof::Status
    setDepthIniParams(const std::map<std::string, std::string> &iniKeyValPairs,
                      bool updateDepthMap = true);

    /**
     * Builds the active mode's depth-compute context from the given ini params.
     */
    aditof::Status
    initPrimaryDepthCompute(const std::map<std::string, std::string> &params);

    /**
     * Validates a two-mode fusion pair and builds both fusion compute contexts.
     */
    aditof::Status configureModeFusion(
        const std::vector<std::pair<uint8_t, uint8_t>> &sequence);

    /**
     * Starts fusion on a single mode (no DMS): LR invalidation, or two LR
     * frames of the same mode.
     */
    aditof::Status startSingleModeFusion();

    /**
     * Writes the method selection and parameters of m_fusionConfig into params.
     */
    void applyFusionParams(std::map<std::string, std::string> &params) const;

    /**
     * Clears the fusion state.
     */
    void resetFusionState();

    // Short/Long Range classification of an available, non-PCM mode.
    bool isShortRangeSensorMode(uint8_t mode) const;
    bool isLongRangeSensorMode(uint8_t mode) const;

    // Whether the linked depth compute library can run algorithm.
    bool isDepthAlgorithmSupported(aditof::DepthAlgorithm algorithm) const;

    /**
     * Moves the mode fusion and lens scatter params out of the standard
     * params into their own per-mode params, filling in built-in defaults.
     */
    void separateAlgorithmParams();

    aditof::Status startRecording(std::string &filePath) override;
    aditof::Status stopRecording() override;
    uint32_t getRecordedFrameCount() const override;
    void normalizeABBuffer(uint16_t *abBuffer, uint16_t abWidth,
                           uint16_t abHeight, bool advanceScaling,
                           bool useLogScaling) override;
    aditof::Status normalizeABFrame(aditof::Frame *frame, bool advanceScaling,
                                    bool useLogScaling) override;
    aditof::Status
    setSensorConfiguration(const std::string &sensorConf) override;

    aditof::Status setPlaybackFile(std::string &filePath) override;
    void UpdateDepthParamsMap(bool update, const char *index,
                              std::string value);

  private:
    using noArgCallable = std::function<aditof::Status()>;

    // Configuration and calibration managers (Phase 1 refactoring)
    std::unique_ptr<aditof::CameraConfiguration> m_config;
    std::unique_ptr<aditof::CalibrationManager> m_calibrationMgr;
    // ADSD3500 hardware controller (Phase 2A refactoring)
    std::unique_ptr<aditof::Adsd3500Controller> m_adsd3500Ctrl;
    // Recording and playback manager (Phase 2B refactoring)
    std::unique_ptr<aditof::RecordingManager> m_recordingMgr;
    // Sensor configuration helper (Phase 2C refactoring)
    std::unique_ptr<aditof::SensorConfigHelper> m_sensorConfigHelper;
    // Depth parameter mapper (Phase 2D refactoring)
    std::unique_ptr<aditof::DepthParameterMapper> m_depthParamMapper;
    // Camera initialization manager (Phase 8A refactoring)
    std::unique_ptr<aditof::CameraInitializationManager> m_initManager;
    // Camera frame acquisition manager (Phase 8C refactoring)
    std::unique_ptr<aditof::CameraFrameAcquisitionManager> m_frameAcqManager;
    // RGB + point cloud fusion
    std::unique_ptr<aditof::RgbdFusionManager> m_rgbdFusion;

    aditof::CameraDetails m_details;
    std::shared_ptr<aditof::DepthSensorInterface> m_depthSensor;
    std::shared_ptr<aditof::Adsd3500HardwareInterface> m_adsd3500Hardware;
    std::unordered_map<std::string, std::string> m_controls;
    std::map<std::string, noArgCallable> m_noArgCallables;
    aditof::ADSDErrors m_adsdErrors;

    bool m_devStarted;
    bool m_devStreaming;
    bool m_adsd3500Enabled;
    bool m_adsd3500_master;
    bool m_isOffline;
    std::string m_netLinkTest;

    std::vector<uint8_t> m_rgbdCalibBuf;

    uint8_t m_depthBitsPerPixel;
    uint8_t m_abBitsPerPixel;
    uint8_t m_confBitsPerPixel;
    bool m_depthEnabled;
    bool m_abEnabled;
    bool m_confEnabled;
    bool m_xyzEnabled;
    bool m_rgbEnabled;
    // RGB camera used in this mode: rgbCameraEnable and not PCM.
    bool m_rgbOutputs = false;
    bool m_xyzSetViaApi;
    bool m_pcmFrame;
    std::vector<aditof::DepthSensorModeDetails> m_availableSensorModeDetails;
    std::vector<uint8_t> m_availableModes;
    aditof::DepthSensorModeDetails m_modeDetailsCache;
    std::vector<std::pair<std::string, int32_t>> m_sensor_settings;
    int16_t m_cameraFps;
    // NOTE: Configuration settings now managed by m_config:
    // - m_fsyncMode, m_mipiOutputSpeed, m_isdeskewEnabled
    // - m_enableTempCompenstation, m_enableMetaDatainAB, m_enableEdgeConfidence
    // - m_configDmsSequence, m_iniKeyValPairs
    // - m_depth_params_map, m_depth_params_map_reset
    // NOTE: Calibration data now managed by m_calibrationMgr:
    // - m_rawCCBData, m_xyz_dealias_data, m_xyzTable
    std::pair<std::string, std::string> m_adsd3500FwGitHash;
    int m_adsd3500FwVersionInt;
    int m_modesVersion;
    bool m_enableDepthCompute;
    std::string m_initConfigFilePath;
    bool m_userJsonLoaded = false;
    bool m_rawBypassWritten = false; // True while the chip has bypass enabled
    aditof::ImagerType m_imagerType;
    bool m_rotationEnabled =
        false; // True if XYZ tables and frames are rotated 90° CW
    uint8_t m_dmsAlternateMode =
        0xFF; // Second mode of the active DMS pair, 0xFF = none configured
    bool m_fusionRequested = false;       // Set only while setModeFusion() runs
    bool m_fusionSetupInProgress = false; // Mutes setMode() param logging
    bool m_fusionActive = false; // Fusion contexts built (or recorded, offline)
    aditof::ModeFusionConfig m_fusionConfig; // Requested/active fusion
    std::vector<std::pair<uint8_t, uint8_t>>
        m_fusionSequence;     // Empty for single-mode methods (no DMS)
    uint16_t m_fusionFps = 0; // Sensor fps requested while fused, 0 = ini fps

#ifdef HAS_RGB_CAMERA
    // Per-start counters behind the RGB-versus-depth sync log lines.
    struct RgbSyncStats {
        bool sizeMismatchLogged = false;
        uint64_t depthFrames = 0;
        uint64_t dropped = 0; // depth frames without an RGB pair
        uint32_t consecutiveDrops = 0;
        uint64_t skipped = 0;       // RGB frames whose depth frame was lost
        uint64_t fusionPartner = 0; // RGB frames of a fused pair's other half
        bool paired = false;        // At least one pair since start()
        std::chrono::steady_clock::time_point started;
        double waitSumMs = 0.0;
        double waitMaxMs = 0.0;
        uint64_t depthAheadSum = 0;
        size_t depthAheadMax = 0;
        // RGB frame number minus depth frame number, from the first pair.
        bool haveOffset = false;
        uint32_t offset = 0;
        // RGB frame that belongs to a later depth frame.
        bool heldValid = false;
        aditof::RGBFrame held;
        std::chrono::steady_clock::time_point lastSummary;
    } m_rgbSync;
    // One more depth frame in a row without RGB fails requestFrame().
    static constexpr uint32_t MAX_CONSECUTIVE_RGB_DROPS = 2;
    // Finds the RGB frame of the frame's depth frame; false when it has none.
    bool pairRgbFrame(aditof::Frame *frame, BufferProcessor &bufProc,
                      aditof::RGBFrame &rgbFrame);
    // Fills "rgb" and "xyz_color" of a frame from the paired RGB image
    // (nullptr when none was paired).
    aditof::Status fillRgbOutputs(aditof::Frame *frame,
                                  const aditof::RGBFrame *rgbFrame);
    // Points of the frame, nullptr when it has no xyz.
    static int16_t *frameXyz(aditof::Frame *frame);
    // Adds the paired RGB image to an active recording.
    void recordRgb(aditof::Frame *frame, const aditof::RGBFrame &rgbFrame);
    // Playback: fills "rgb" and "xyz_color" from the recorded RGB image.
    void applyRecordedRgb(aditof::Frame *frame);
    std::vector<uint8_t> m_playbackRgb;
    std::unique_ptr<aditof::RGBSensor> m_rgbSensor;
    struct {
        bool detected;    // Hardware detection result from enumeration
        bool enabled;     // Runtime operational state after successful open()
        std::string path; // Device path (e.g., "/dev/video0")
        aditof::Status openStatus; // Result of RGBSensor::open()
    } m_rgbStatus;
#endif
};

#endif // CAMERA_ITOF_H
