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
#ifndef CAMERA_H
#define CAMERA_H

#include "aditof/adsd_errs.h"
#include "aditof/rgbd_coregistration.h"
#include "camera_definitions.h"
#include "sdk_exports.h"
#include "status_definitions.h"

#include <functional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace aditof {

class Frame;
class DepthSensorInterface;

/**
 * @class Camera
 * @brief Manipulates the underlying camera system
 */
class SDK_API Camera {
  public:
    /**
     * @brief Destructor
     */
    virtual ~Camera() = default;

    /**
     * @brief Initialize the camera. This is required before performing any
     * operation on the camera.
     * @param configFilepath - The JSON configuration files which should be specific to the given module.
     * The expected value is a file name (including extension) or left empty.
     * @return Status
     */
    virtual Status initialize(const std::string &configFilepath = {}) = 0;

    /**
     * @brief Start the camera. This starts the streaming of data from the
     * camera.
     * @return Status
     */
    virtual Status start() = 0;

    /**
     * @brief Stop the camera. This makes the camera to stop streaming.
     * @return Status
     */
    virtual Status stop() = 0;

    /**
     * @brief Puts the camera into the given mode.
     * @param mode - The mode of the camera
     * @return Status
     */
    virtual Status setMode(const uint8_t &mode) = 0;

    /**
     * @brief Get the Depth Compute Library ini parameters
     * @param params - a dictionary of parameters
     * @return Status
    */
    virtual Status
    getFrameProcessParams(std::map<std::string, std::string> &params) = 0;

    /**
     * @brief Set the Depth Compute Library ini parameters
     * @param[in] params - a dictionary of parameters
     * @param[in] mode - camera mode for which to apply parameters
     * @return Status
    */
    virtual Status
    setFrameProcessParams(std::map<std::string, std::string> &params,
                          int32_t mode) = 0;

    /**
     * @brief Returns all the modes that are supported by the camera
     * @param[out] availableModes
     * @return Status
     */
    virtual Status
    getAvailableModes(std::vector<uint8_t> &availableModes) const = 0;

    /**
     * @brief Captures data from the camera and assigns it to the given frame.
     * @param[in,out] frame - The frame to which the camera data should be assigned
     * @param[in] index - Frame index for offline playback mode [default: 0]
     * @return Status
     */
    virtual Status requestFrame(Frame *frame, uint32_t index = 0) = 0;

    /**
     * @brief Scale AB image with logarithmic base 10.
     * @param abBuffer - Pointer to the AB buffer
     * @param abWidth - Width (in pixels) of the AB buffer
     * @param abHeight - Height (in pixels) of the AB buffer
     * @param advanceScaling - If is true then use advance AB scaling.
     * @param useLogScaling - If is false is applied the normalization
     * between 0 and 255,
     * if is true is applied normalization between 0 and 255 and log10
     * @return Status
     */
    virtual void normalizeABBuffer(uint16_t *abBuffer, uint16_t abWidth,
                                   uint16_t abHeight, bool advanceScaling,
                                   bool useLogScaling) = 0;

    /**
     * @brief Scale AB image with logarithmic base 10 in a Frame instance.
     * @param frame - The frame of the camera
     * @param advanceScaling - If is true then use advance AB scaling.
     * @param useLogScaling - If is false is applied the normalization
     * between 0 and 255,
     * if is true is applied normalization between 0 and 255 and log10
     * @return Status
     */
    virtual aditof::Status normalizeABFrame(aditof::Frame *frame,
                                            bool advanceScaling,
                                            bool useLogScaling) = 0;

    /**
     * @brief Gets the current details of the camera
     * @param[out] details
     * @return Status
     */
    virtual Status getDetails(CameraDetails &details) const = 0;

    /**
     * @brief Gets the camera's list of controls
     * @param[out] controls
     * @return Status
     */
    virtual Status
    getAvailableControls(std::vector<std::string> &controls) const = 0;

    /**
     * @brief Sets a specific camera control
     * @param[in] control - Control name
	 * @param[in] value - Control value
     * @return Status
     */
    virtual Status setControl(const std::string &control,
                              const std::string &value) = 0;

    /**
     * @brief Gets the value of a specific camera control
     * @param[in] control - Control name
	 * @param[out] value - Control value
     * @return Status
     */
    virtual Status getControl(const std::string &control,
                              std::string &value) const = 0;

    /**
     * @brief Gets the sensor of the camera. This gives direct access
     * to low level configuration of the camera sensor.
     * @return std::shared_ptr<DepthSensorInterface>
     */
    virtual std::shared_ptr<DepthSensorInterface> getSensor() = 0;

    /**
     * @brief Enable the generation of a XYZ frame. The XYZ frame can be enabled
     * or disabled through .ini configuration file but if this method is explicitly called
     * then it will override the option in the .ini file. By default XYZ frame is disabled.
     * @param[in] enable - set to true to enable the generation of XYZ, set to false otherwise.
     * @return Status
     */
    virtual Status enableXYZframe(bool enable) = 0;

    /**
     * @brief Save the CFG content which is obtained from module memory to a given file path.
     * @param[in] filepath - A path to a file (including file name and extension) where the
     *                       CFG should be stored.
     * @return Status
     */
    virtual Status saveModuleCFG(const std::string &filepath) const = 0;

    /**
     * @brief Save the CCB content which is obtained from module memory to a given file path.
     * @param[in] filepath - A path to a file (including file name and extension) where the
     *                       CCB should be stored.
     * @return Status
     */
    virtual Status saveModuleCCB(const std::string &filepath) = 0;

    /**
     * @brief Enable or disable the depth processing on the frames received from the sensor
     * Must be called after getFrame() where the depth processing happens.
     * @param[in] enable - set to true to enable depth processing. Set to false otherwise.
     * @return Status
     */
    virtual Status enableDepthCompute(bool enable) = 0;

    /**
     * @brief Enables or disables FSYNC toggle for ADSD3500
     * @param[in] mode - 2 = Fsync pin set as HiZ ; 1 = Toggle at user specified framerate ; 0 = Toggle controlled via adsd3500ToggleFsync ;
     * @return Status
     */
    virtual Status adsd3500SetToggleMode(int mode) = 0;

    /**
     * @brief Toggles ADSD3500 FSYNC once if automated FSYNC is disabled
     * @return Status
     */
    virtual Status adsd3500ToggleFsync() = 0;

    /**
     * @brief Set the AB invalidation threshold
     * @param[in] threshold
     * @return Status
     */
    virtual Status adsd3500SetABinvalidationThreshold(int threshold) = 0;

    /**
     * @brief Get the AB invalidation threshold
     * @param[out] threshold
     * @return Status
     */
    virtual Status adsd3500GetABinvalidationThreshold(int &threshold) = 0;

    /**
     * @brief Set the confidence threshold
     * @param[in] threshold
     * @return Status
     */
    virtual Status adsd3500SetConfidenceThreshold(int threshold) = 0;

    /**
     * @brief Get the confidence threshold
     * @param[out] threshold
     * @return Status
     */
    virtual Status adsd3500GetConfidenceThreshold(int &threshold) = 0;

    /**
     * @brief Enable/disable the JBLF filter
     * @param[in] enable
     * @return Status
     */
    virtual Status adsd3500SetJBLFfilterEnableState(bool enable) = 0;

    /**
     * @brief Get the JBLF enabled state
     * @param[out] enabled
     * @return Status
     */
    virtual Status adsd3500GetJBLFfilterEnableState(bool &enabled) = 0;

    /**
     * @brief Set the JBLF filter size
     * @param[in] size - Supported sizes are: 3, 5, 7
     * @return Status
     */
    virtual Status adsd3500SetJBLFfilterSize(int size) = 0;

    /**
     * @brief Get the JBLF filter size
     * @param[out] size
     * @return Status
     */
    virtual Status adsd3500GetJBLFfilterSize(int &size) = 0;

    /**
     * @brief Set the radial threshold min
     * @param[in] threshold
     * @return Status
     */
    virtual Status adsd3500SetRadialThresholdMin(int threshold) = 0;

    /**
     * @brief Get the radial threshold min
     * @param[out] threshold
     * @return Status
     */
    virtual Status adsd3500GetRadialThresholdMin(int &threshold) = 0;

    /**
     * @brief Set the radial threshold max
     * @param[in] threshold
     * @return Status
     */
    virtual Status adsd3500SetRadialThresholdMax(int threshold) = 0;

    /**
     * @brief Get the radial threshold max
     * @param[out] threshold
     * @return Status
     */
    virtual Status adsd3500GetRadialThresholdMax(int &threshold) = 0;

    /**
     * @brief Get the sensor temperature
     * @param[out] tmpValue - Values in Celsius degree
     * @return Status
     */
    virtual Status adsd3500GetSensorTemperature(uint16_t &tmpValue) = 0;

    /**
     * @brief Get the laser temperature
     * @param[out] tmpValue - Values in Celsius degree
     * @return Status
     */
    virtual Status adsd3500GetLaserTemperature(uint16_t &tmpValue) = 0;

    /**
     * Get the ASDSD3500 firmware version from the ADSD3500
     * @param[out] fwVersion - the ADSD3500 firmware version
     * @param[out] fwHash - the ADSD3500 firmware git commit hash
    */
    virtual Status adsd3500GetFirmwareVersion(std::string &fwVersion,
                                              std::string &fwHash) = 0;

    /**
     * @brief Set ADSD3500 MIPI output speed
     * @param[in] speed - See "Set MIPI Output Speed" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetMIPIOutputSpeed(uint16_t speed) = 0;

    /**
     * @brief Set Enable Deskew at stream on
     * @param[in] value - See "Set Enable Deskew at stream on" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetEnableDeskewAtStreamOn(uint16_t value) = 0;

    /**
     * @brief Get ADSD3500 MIPI output speed
     * @param[out] speed - See "Get MIPI Output Speed" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500GetMIPIOutputSpeed(uint16_t &speed) = 0;

    /**
     * @brief Get error code from the imager
     * @param[out] errcode - See "Get Imager Error Code" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500GetImagerErrorCode(uint16_t &errcode) = 0;

    /**
     * @brief Set the delay for VCSEL - ADSD3100 imager only
     * @param[in] delay - See "Set VCSEL Delay" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetVCSELDelay(uint16_t delay) = 0;

    /**
     * @brief Get the delay for VCSEL - ADSD3100 imager only
     * @param[out] delay - See "Get VCSEL Delay" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500GetVCSELDelay(uint16_t &delay) = 0;

    /**
     * @brief Set JBLF Max Edge Threshold
     * @param[in] threshold - See "Set JBLF Max Edge Threshold" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetJBLFMaxEdgeThreshold(uint16_t threshold) = 0;

    /**
     * @brief Get JBLF Max Edge Threshold
     * @param[out] threshold - See "Get JBLF Max Edge Threshold" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetJBLFABThreshold(uint16_t threshold) = 0;

    /**
     * @brief Set JBLF Gaussian Sigma
     * @param[in] value - See "Set JBLF Gaussian Sigma" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetJBLFGaussianSigma(uint16_t value) = 0;

    /**
     * @brief Get JBLF Gaussian Sigma
     * @param[out] value - See "Get JBLF Gaussian Sigma" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500GetJBLFGaussianSigma(uint16_t &value) = 0;

    /**
     * @brief Set JBLF Exponential Term
     * @param[in] value - See "Set JBLF Exponential Term" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetJBLFExponentialTerm(uint16_t value) = 0;

    /**
     * @brief Get JBLF Exponential Term
     * @param[out] value - See "Get JBLF Exponential Term" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500GetJBLFExponentialTerm(uint16_t &value) = 0;

    /**
     * @brief Get Frame Rate
     * @param[out] fps - See "Get Frame Rate" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status, int32_t mode
     */
    virtual Status adsd3500GetFrameRate(uint16_t &fps) = 0;

    /**
     * @brief Set Frame Rate
     * @param[out] fps - See "Set Frame Rate" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetFrameRate(uint16_t fps) = 0;

    /**
     * @brief Set Enable Edge Confidence
     * @param[in] value - See "Set Enable Edge Confidence" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetEnableEdgeConfidence(uint16_t value) = 0;

    /**
     * @brief Get Temperature Compensation Status
     * @param[out] value - See "Get Temperature Compensation Status" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status
    adsd3500GetTemperatureCompensationStatus(uint16_t &value) = 0;

    /**
     * @brief Set Enable Phase Invalidation
     * @param[out] value - See "Set Enable Phase Invalidation" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetEnablePhaseInvalidation(uint16_t value) = 0;

    /**
     * @brief Set Enable Temperature Compensation
     * @param[out] value - See "Set Enable Temperature Compensation" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual Status adsd3500SetEnableTemperatureCompensation(uint16_t value) = 0;

    /**
     * @brief Set Enable Metadata in the AB frame
     * @param[in] value - See "Enable/Disable Output Metadata in AB Frame" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual aditof::Status adsd3500SetEnableMetadatainAB(uint16_t value) = 0;

    /**
     * @brief Get state of Enable Metadata in the AB frame
     * @param[out] value - See "Get Output Metadata in AB Frame status" at https://wiki.analog.com/resources/eval/user-guides/eval-adtf3175x-adsd3500
     * @return Status
     */
    virtual aditof::Status adsd3500GetEnableMetadatainAB(uint16_t &value) = 0;

    /**
     * @brief Generic ADSD3500 function for commands not defined in the SDK (yet)
     * @param[in] reg - 16-bit ADSD3500 register
     * @param[in] value - 16-bit value to write to the register
     * @return Status
     */
    virtual Status adsd3500SetGenericTemplate(uint16_t reg, uint16_t value) = 0;

    /**
     * @brief Generic ADSD3500 function for commands not defined in the SDK (yet)
     * @param[in] reg - 16-bit ADSD3500 register
     * @param[out] value - 16-bit value read from the register
     * @return Status
     */
    virtual Status adsd3500GetGenericTemplate(uint16_t reg,
                                              uint16_t &value) = 0;
    /**
     * @brief Returns the chip status
     * @param[out] chipStatus - chip status (error) value
     * @param[out] imagerStatus - imager status (error) value
     * @return Status
     */
    virtual Status adsd3500GetStatus(int &chipStatus, int &imagerStatus) = 0;

    /**
     * @brief Enable/disable ccb as master 
     * @param[in] disable - set to: 1 - disable, 0 - enable
     * @return Status
     */
    virtual Status adsd3500DisableCCBM(bool disable) = 0;

    /**
     * @brief Check whether CCB as master is supported or not.
     * @param[out] supported - Will be set to true in case CCBM is supported
     * @return Status
     */
    virtual Status adsd3500IsCCBMsupported(bool &supported) = 0;

    /**
     * @brief Allows enabling or disabling the Dynamic Mode Switching.
     * NOTE: This must be enabled before configuring the sequence!
     * @param[in] enable - Set to true to enable and false to disable
     * @return Status
     */
    virtual aditof::Status
    adsd3500setEnableDynamicModeSwitching(bool enable) = 0;

    /**
     * @brief Configures the sequence to be captured.
     * @param[in] sequence - accepts a list of maximum 8 pairs. The first item of the pair refers to the mode
     * to be captured and the second item refers to how many times the mode should be repeated before moving
     * on to the next pair. The entire sequence will repeat over and over again until streaming is stopped.
     * The first item must be a valid mode. The modes being sequenced must have the exact same resolution.
     * The second item must be between 0 and 15. If 0 is set, the mode will be skipped (will repeat 0 times).
     * Usage example 1:
     * calling this: adsds3500setDynamicModeSwitchingSequence( { {6, 1}, {5, 2}, {2, 3}, {3, 4}, {2, 5} } );
     * will create sequence: 655222333322222655222...
     *
     * Usage example 2:
     * calling this: adsds3500setDynamicModeSwitchingSequence( { {6, 15}, {6, 15}, {6, 15}, {6, 15}, {6, 15}, {5, 1} } );
     * will create sequence: 6666(75 times)5666...
     *
     * NOTE: Only ADSD3030 supports setting how many times the mode should be repeated!
     * @return Status
     */
    virtual aditof::Status adsds3500setDynamicModeSwitchingSequence(
        const std::vector<std::pair<uint8_t, uint8_t>> &sequence) = 0;

    /**
     * @brief Starts mode fusion; call it instead of setMode().
     *
     * Methods (see ModeFusionMethod); Short/Long Range per isShortRangeMode()
     * and isLongRangeMode() (CCB ProcessModeFlag if set, else ADTF3066: SR 0,
     * 1, 3, 6 and LR 7, 8):
     * - SrLr: firstMode/secondMode are one SR and one LR mode of equal
     *   resolution. IsSRFrameFirst is 1 when firstMode is the
     *   SR mode. Dynamic Mode Switching and metadata in AB are configured
     *   internally.
     * - LrInvalidation: firstMode is a single SR or LR mode; output at the
     *   full sensor frame rate.
     * - TwoLrFrames: firstMode/secondMode are LR modes of equal
     *   resolution, the same mode or two different ones; firstMode is
     *   frame A.
     * SrLr and TwoLrFrames fuse two frames into one, i.e. output arrives at
     * half the sensor frame rate. No JSON config is needed.
     * Method parameters are the modes' DepthAlgorithm::ModeFusion params
     * (built-in defaults unless changed via the JSON config or
     * setFrameProcessParams()); the edge-confidence ISP output is enabled
     * when edgeConfidenceEnabled=1. Lens scatter compensation is disabled.
     * adsd3500SetFrameRate() may be called afterwards to set the sensor rate.
     * Fusion ends with the next setMode() call. After stop(), call
     * setModeFusion() again before start().
     *
     * @param[in] config - fusion method and modes
     * @return Status::UNAVAILABLE in playback,
     *         Status::INVALID_ARGUMENT for invalid modes or parameters; an
     *         invalid pair logs the valid second modes (see
     *         getModeFusionPartners())
     */
    virtual aditof::Status setModeFusion(const ModeFusionConfig &config) {
        (void)config;
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Reports the active mode fusion. In playback, reports the fusion
     * the recording was made with (method and modes only).
     * @param[out] config - active configuration; method is
     *             ModeFusionMethod::None when fusion is inactive
     * @return Status
     */
    virtual aditof::Status getModeFusion(ModeFusionConfig &config) const {
        config = ModeFusionConfig{};
        config.method = ModeFusionMethod::None;
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Modes that can be fused with a mode by a fusion method, i.e.
     * valid ModeFusionConfig::secondMode values for firstMode = mode.
     *
     * - SrLr: the Long Range modes of equal resolution for a Short Range
     *   mode, the Short Range modes of equal resolution for a Long Range one.
     * - TwoLrFrames: the Long Range modes of equal resolution, mode included.
     * - LrInvalidation: none, it fuses a single mode.
     * The set is empty when the mode cannot lead the method (e.g. a PCM mode).
     * Call after initialize().
     *
     * @param[in] method - fusion method
     * @param[in] mode - first mode of the pair
     * @param[out] partners - (mode number, mode name) pairs, the name being
     *             resolution and range, e.g. "1024x1024 Long Range"
     * @return Status::INVALID_ARGUMENT for ModeFusionMethod::None or a mode
     *         the camera does not have; Status::UNAVAILABLE in playback
     */
    virtual aditof::Status getModeFusionPartners(
        ModeFusionMethod method, uint8_t mode,
        std::set<std::pair<uint8_t, std::string>> &partners) const {
        (void)method;
        (void)mode;
        partners.clear();
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Enables or disables lens scatter compensation; applied at the
     * next setMode() call.
     *
     * Each non-PCM mode's DepthAlgorithm::LensScatter params join its
     * standard depth params, and the CCB is read for host depth compute;
     * disabling leaves the standard params only. setMode() then outputs raw
     * frames (raw bypass) and computes depth on the host. Lens scatter
     * compensation and mode fusion are mutually exclusive, whatever the
     * loaded params say: their params are kept apart, setModeFusion()
     * disables lens scatter, and the setMode() that applies it ends any
     * active mode fusion.
     *
     * @param[in] enable - true to enable lens scatter compensation
     * @return Status::UNAVAILABLE in playback or without the lens scatter
     *         depth compute library
     */
    virtual aditof::Status setLensScatterCompensation(bool enable) {
        (void)enable;
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Selects where lens scatter compensation runs; applied at the
     * next setMode() call.
     *
     * LensScatterBackend::Auto (default) uses CUDA on NVIDIA when its library
     * loads and a GPU is usable, else NEON; it also switches to NEON when the
     * CUDA lens scatter fails to initialize. NEON runs in the standard depth
     * compute library and needs libfftw3f.so.3; CUDA runs in the lens scatter
     * library (libtofi_ls_*.so).
     *
     * @param[in] backend - backend to use
     * @return Status::UNAVAILABLE in playback or when backend is not available
     */
    virtual aditof::Status setLensScatterBackend(LensScatterBackend backend) {
        (void)backend;
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Lens scatter backends the installed depth compute libraries
     * provide (LensScatterBackend::Neon, LensScatterBackend::Cuda).
     * @param[out] backends - available backends
     * @return Status
     */
    virtual aditof::Status
    getLensScatterBackends(std::vector<LensScatterBackend> &backends) const {
        backends.clear();
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Backend lens scatter compensation runs on, as resolved from the
     * setLensScatterBackend() selection.
     * @param[out] backend - LensScatterBackend::Neon or LensScatterBackend::Cuda
     * @return Status::UNAVAILABLE when no backend is available
     */
    virtual aditof::Status
    getLensScatterBackend(LensScatterBackend &backend) const {
        backend = LensScatterBackend::Auto;
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Rotates the RGB image 180 degrees, for an RGB camera mounted
     * upside down; applied at the next setMode() call.
     *
     * Sets rgbRotate180 in every mode's depth params, so the choice is kept by
     * setMode() and saved by saveDepthParamsToJsonFile(). The rgb and
     * xyz_color outputs and recordings then carry the upright image.
     * Call after initialize().
     *
     * @param[in] enable - true to rotate the RGB image 180 degrees
     * @return Status::UNAVAILABLE in playback or before initialize()
     */
    virtual aditof::Status setRgbRotate180(bool enable) {
        (void)enable;
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Depth params of one algorithm for a mode, as saved in its own
     * config section ("mode-fusion", "lens-scatter"); None gives the
     * standard params. Change them with setFrameProcessParams().
     * @param[in] algorithm - algorithm whose params to read
     * @param[in] mode - mode number
     * @param[out] params - parameter name -> value
     * @return Status::INVALID_ARGUMENT if the mode has no such params
     */
    virtual aditof::Status
    getDepthAlgorithmParams(DepthAlgorithm algorithm, uint16_t mode,
                            std::map<std::string, std::string> &params) {
        (void)algorithm;
        (void)mode;
        params.clear();
        return aditof::Status::UNAVAILABLE;
    }

    /**
     * @brief Depth algorithms the linked depth compute library can run.
     *
     * TEMPORARY (two depth compute libraries): for now lens scatter and
     * mode fusion come from separate builds of the library; the lens scatter
     * build alone supports only DepthAlgorithm::LensScatter, which
     * initialize() then enables. Once one library has every algorithm, all
     * are supported.
     * @param[out] algorithms - supported algorithms
     * @return Status
     */
    virtual aditof::Status
    getSupportedDepthAlgorithms(std::vector<DepthAlgorithm> &algorithms) const {
        algorithms = {DepthAlgorithm::None};
        return aditof::Status::UNAVAILABLE;
    }

    /**
    * @brief Read serial number from camera and update cache
    * @param[out] serialNumber - Will contain serial number
    * @param[in] useCacheValue - If it is false it will
    *  read from camera and if it is true it will
    *  return serialNumber from cache
    * @return Status
    */
    virtual Status readSerialNumber(std::string &serialNumber,
                                    bool useCacheValue = false) = 0;

    /**
     * @brief Provides the type of the imager
     * @param[out] imagerType - Will be set with the imager type
     * @return Status
     */
    virtual Status getImagerType(ImagerType &imagerType) const = 0;

    /**
     * @brief Save ini file to json format
     * @param savePathFile - Path to save json file
     * @return Status
     */
    virtual aditof::Status
    saveDepthParamsToJsonFile(const std::string &savePathFile) = 0;

    /**
     * @brief Load adsd parameters from json file.
     * Need setMode to apply
     * @param pathFileloadDepthParamsFromJsonFile - Path to load from json file
     * @param mode_in_use - If >= 0, only this mode's entry is (re)loaded and
     *        every other already-loaded mode is left untouched, so calling
     *        this once per mode (e.g. once for each side of a Dynamic Mode
     *        Switching pair) tunes both from the same or different JSON
     *        files. If < 0 (default), every mode found in the file replaces
     *        the whole map.
     * @return Status
     */
    virtual aditof::Status loadDepthParamsFromJsonFile(
        const std::string &pathFileloadDepthParamsFromJsonFile,
        const int16_t mode_in_use = -1) = 0;

    /**
     * @brief Reset the ini parameters from the chip and sets the ones stored in CCB
     * @param mode - Camera mode to be reset
     * @return Status
     */
    virtual aditof::Status
    adsd3500ResetIniParamsForMode(const uint16_t mode) = 0;

    /**
     * @brief Set sensor configutation table
     * @param sensorConf - Configuration table name string like
     * e.g. standard, standardraw, custom and customraw
     * @return Status
     */
    virtual aditof::Status
    setSensorConfiguration(const std::string &sensorConf) = 0;

    /**
     * @brief Start recording frames to a file
     * @param[in] filePath - Path to the file where frames will be recorded
     * @return Status
     */
    virtual aditof::Status startRecording(std::string &filePath) = 0;

    /**
     * @brief Stop the current recording session
     * @return Status
     */
    virtual aditof::Status stopRecording() = 0;

    /**
     * @brief Set the file to use for frame playback
     * @param[in] filePath - Path to the playback file
     * @return Status
     */
    virtual aditof::Status setPlaybackFile(std::string &filePath) = 0;

    /** 
     * @brief Get the number of frames written during recording (depth+RGB pairs)
     * @return uint32_t - number of complete frames written
     */
    virtual uint32_t getRecordedFrameCount() const = 0;

    /**
     * @brief Get depth processing parameters for a specific mode
     * @param[in] mode - Camera mode number
     * @param[out] params - Map to store the depth parameters
     * @return Status
     */
    virtual aditof::Status
    getDepthParamtersMap(uint16_t mode,
                         std::map<std::string, std::string> &params) = 0;

    /**
     * @brief Reset depth processing parameters to default values
     * @return Status
     */
    virtual aditof::Status resetDepthProcessParams() = 0;

    /**
     * @brief Enable or disable 90-degree clockwise rotation.
     * @param[in] enable - true to enable rotation, false to disable
     * @return Status
     */
    virtual aditof::Status setRotationEnabled(bool enable) = 0;

    /**
     * @brief Read the RGBD calibration stored in flash (command 0x30).
     *
     * Issues the GET_RGBD_CALIBRATION_DATA burst command (0x30) to the
     * ADSD3500 and returns the 160-byte response.  The response contains
     * 40 IEEE-754 LE float32 values:
     *   [0 –13] ToF intrinsics  (active mode: binning, crop and rotation
     *                            applied by the SDK)
     *   [14–27] RGB intrinsics  (flash chunk 0x61)
     *   [28–39] Extrinsics rgb2tof — rotation then translation (metres)
     *
     * Pass the result to RGBDCoregistration::loadCalibrationFrom160Bytes().
     *
     * Recordings made with RGB carry this calibration in their header, so in
     * playback the call returns it from the file instead of the chip.
     *
     * @param[out] data  160-byte buffer populated on success.
     * @return Status::OK on success; Status::UNAVAILABLE if the chip has
     *         not been provisioned (status 0x2E/0x2F/0x30 from firmware) or,
     *         in playback, the recording has no calibration.
     */
    virtual aditof::Status readRGBDCalibrationFromChip(uint8_t data[160]) = 0;

    /**
     * @brief Get the RGBD calibration (command 0x30), decoded.
     *
     * Same source and timing rules as readRGBDCalibrationFromChip(). ToF
     * intrinsics follow the active mode and rotation; extrinsics are tof2rgb
     * with the translation in mm.
     *
     * @param[out] calib Decoded calibration, written only on success.
     * @return Status::OK on success; Status::UNAVAILABLE if there is no
     *         calibration.
     */
    virtual aditof::Status
    getRGBDCalibration(aditof::RGBDCalibration &calib) = 0;
};

} // namespace aditof

#endif // CAMERA_H
