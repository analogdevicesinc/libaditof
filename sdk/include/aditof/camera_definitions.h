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
#ifndef CAMERA_DEFINITIONS_H
#define CAMERA_DEFINITIONS_H

#include "connections.h"
#include "frame_definitions.h"
#include "status_definitions.h"

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

/**
 * @brief Namespace aditof
 */
namespace aditof {

class Frame;

/**
 * @struct IntrinsicParameters
 * @brief Describes the intrinsic parameters of a camera.
 */
struct IntrinsicParameters {
    /**
     * @brief fx
     */
    float fx;

    /**
     * @brief fy
     */
    float fy;

    /**
     * @brief cx
     */
    float cx;

    /**
     * @brief cy
     */
    float cy;

    /**
     * @brief codx
     */
    float codx;

    /**
     * @brief cody
     */
    float cody;

    /**
     * @brief k1
     */
    float k1;

    /**
     * @brief k2
     */
    float k2;

    /**
     * @brief k3
     */
    float k3;

    /**
     * @brief k4
     */
    float k4;

    /**
     * @brief k5
     */
    float k5;

    /**
     * @brief k6
     */
    float k6;

    /**
     * @brief p2
     */
    float p2;

    /**
     * @brief p1
     */
    float p1;
};

/**
 * @struct CameraDetails
 * @brief Describes the properties of a camera.
 */
struct CameraDetails {
    /**
     * @brief Camera identification
     */
    std::string cameraId;

    /**
     * @brief The mode in which the camera operates
     */
    std::int8_t mode;

    /**
     * @brief Details about the frames that camera is capturing
     */
    FrameDetails frameType;

    /**
     * @brief The type of connection with the camera
     */
    ConnectionType connection;

    /**
     * @brief Details about the intrinsic parameters of the camera
     */
    IntrinsicParameters intrinsics;

    /**
     * @brief The U-Boot version that is installed on the embedded system that the camera is attached to.
     */
    std::string uBootVersion;

    /**
     * @brief The kernel version that is installed on the embedded system that the camera is attached to.
     */
    std::string kernelVersion;

    /**
     * @brief The SD card image version on the embedded system that the camera is attached to.
     */
    std::string sdCardImageVersion;

    /**
     * @brief The serial number of camera
     */
    std::string serialNumber;
};

/**
 * @enum ImagerType
 * @brief Types of imagers
 */
enum class ImagerType {
    UNSET,    //!< Value for when the type is unset
    ADSD3100, //!< The ADSD3100 imager
    ADSD3030, //!< The ADSD3030 imager
    ADTF3080, //!< The ADTF3080 imager
    ADTF3066, //!< The ADTF3066 imager
};

/**
 * @brief Types of imagers based on ControlValue
 */

const std::map<ImagerType, std::string> ControlValue{
    {ImagerType::ADSD3100, "1"},
    {ImagerType::ADSD3030, "2"},
    {ImagerType::ADTF3080, "3"},
    {ImagerType::ADTF3066, "4"}};
/**
 * @brief Types of imagers 
 */
const std::map<ImagerType, std::string> imagerType{
    {ImagerType::ADSD3100, "adsd3100"},
    {ImagerType::ADSD3030, "adsd3030"},
    {ImagerType::ADTF3080, "adtf3080"},
    {ImagerType::ADTF3066, "adtf3066"}};

/**
 * @brief Whether a mode is an ADTF3066 long-range (LR) mode (7, 8).
 */
inline bool isAdtf3066LongRangeMode(uint8_t mode) {
    return mode == 7 || mode == 8;
}

/**
 * @brief Whether a mode is an ADTF3066 short-range (SR) mode (0, 1, 3, 6).
 */
inline bool isAdtf3066ShortRangeMode(uint8_t mode) {
    return mode == 0 || mode == 1 || mode == 3 || mode == 6;
}

/**
 * @enum CcbProcessMode
 * @brief ProcessModeFlag values of the CCB mode map table.
 */
enum CcbProcessMode : uint8_t {
    CCB_PROCESS_MODE_DEPTH = 0,
    CCB_PROCESS_MODE_PASS_THROUGH = 1,
    CCB_PROCESS_MODE_PCM_PREPENDED = 2,
    CCB_PROCESS_MODE_PCM_APPENDED = 3,
    CCB_PROCESS_MODE_DEPTH_SR = 10,
    CCB_PROCESS_MODE_DEPTH_LR = 11,
};

/**
 * @brief Whether a mode is a long-range (LR) mode. A CCB ProcessModeFlag of
 * depth SR/LR decides; otherwise ADTF3066: modes 7, 8; other imagers: 3 or
 * more frequencies.
 */
inline bool isLongRangeMode(ImagerType imager, uint8_t mode,
                            uint8_t numberOfFrequencies,
                            uint8_t processModeFlag = 0) {
    if (processModeFlag == CCB_PROCESS_MODE_DEPTH_SR ||
        processModeFlag == CCB_PROCESS_MODE_DEPTH_LR) {
        return processModeFlag == CCB_PROCESS_MODE_DEPTH_LR;
    }
    if (imager == ImagerType::ADTF3066) {
        return isAdtf3066LongRangeMode(mode);
    }
    return numberOfFrequencies >= 3;
}

/**
 * @brief Whether a mode is a short-range (SR) mode. A CCB ProcessModeFlag of
 * depth SR/LR decides; otherwise ADTF3066: modes 0, 1, 3, 6; other imagers:
 * 2 frequencies.
 */
inline bool isShortRangeMode(ImagerType imager, uint8_t mode,
                             uint8_t numberOfFrequencies,
                             uint8_t processModeFlag = 0) {
    if (processModeFlag == CCB_PROCESS_MODE_DEPTH_SR ||
        processModeFlag == CCB_PROCESS_MODE_DEPTH_LR) {
        return processModeFlag == CCB_PROCESS_MODE_DEPTH_SR;
    }
    if (imager == ImagerType::ADTF3066) {
        return isAdtf3066ShortRangeMode(mode);
    }
    return numberOfFrequencies == 2;
}

/**
 * @enum DepthAlgorithm
 * @brief Optional depth algorithm; each has its own depth params, kept apart
 * from the standard ones and saved in its own config section.
 */
enum class DepthAlgorithm : uint8_t {
    None = 0,        //!< Standard depth compute
    ModeFusion = 1,  //!< Mode fusion ("mode-fusion" config section)
    LensScatter = 2, //!< Lens scatter compensation ("lens-scatter" section)
};

/**
 * @enum LensScatterBackend
 * @brief Where lens scatter compensation (DepthAlgorithm::LensScatter) runs.
 */
enum class LensScatterBackend : uint8_t {
    Auto = 0, //!< CUDA on NVIDIA when available, else NEON
    Neon = 1, //!< CPU, ARM NEON: standard depth compute library
    Cuda = 2, //!< GPU, CUDA: lens scatter depth compute library
};

/**
 * @enum ModeFusionMethod
 * @brief Mode fusion technique run by the depth-compute library.
 */
enum class ModeFusionMethod : uint8_t {
    None = 0, //!< Fusion inactive
    SrLr = 1, //!< One SR + one LR frame, HDR depth (srlrFusionEnabled)
    LrInvalidation =
        2, //!< Single frame, multipath invalidation (lrInvalEnabled)
    TwoLrFrames =
        3, //!< Two LR frames, flying-pixel rejection (twoLRFramesFusionEnabled)
};

/**
 * @struct ModeFusionConfig
 * @brief Mode fusion request. Method parameters (thresholds, lrInvalType,
 * frameAOutputEnabled, ABFusionEnabled, ...) are the mode's
 * DepthAlgorithm::ModeFusion params: built-in defaults unless changed via
 * the JSON config ("mode-fusion" section) or Camera::setFrameProcessParams().
 */
struct ModeFusionConfig {
    /** @brief Fusion technique */
    ModeFusionMethod method = ModeFusionMethod::SrLr;
    /** @brief Mode leading the sequence; the only mode for LrInvalidation */
    uint8_t firstMode = 0xFF;
    /** @brief Second mode of the pair; unused for LrInvalidation */
    uint8_t secondMode = 0xFF;
};

} // namespace aditof

#endif // CAMERA_DEFINITIONS_H
