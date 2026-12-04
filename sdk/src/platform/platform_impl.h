/*
 * MIT License
 *
 * Copyright (c) 2025 Analog Devices, Inc.
 */
#ifndef PLATFORM_IMPL_H
#define PLATFORM_IMPL_H

#include <aditof/status_definitions.h>
#include <cstdint>
#include <string>
#include <vector>

namespace aditof {
namespace platform {

/**
 * @brief Platform information structure
 */
struct PlatformInfo {
    std::string name;
    std::string architecture;
    std::string videoDevicePrefix;
    std::string mediaController;
};

/**
 * @brief Sensor type enumeration
 */
enum class SensorType { SENSOR_ADSD3500 };

/**
 * @brief Sensor information structure
 */
struct SensorInfo {
    SensorType sensorType;
    std::string driverPath;
    std::string subDevPath;
    std::string captureDev;
};

/**
 * @brief Unified platform implementation (configured via CMake)
 */
class Platform {
  public:
    Platform();
    ~Platform() = default;

    PlatformInfo getPlatformInfo() const;
    std::string getBootloaderVersion() const;
    std::string getKernelVersion() const;
    std::string getSDCardVersion() const;

    Status findToFSensors(std::vector<SensorInfo> &sensors);

    /**
     * @brief Get platform-specific MIPI output speed configuration
     * @return ADSD3500 MIPI speed code (e.g. 1=2.5Gbps, 3=1.5Gbps),
     *         -1=not configured
     */
    int getMipiOutputSpeed() const;

    /**
     * @brief Get platform-specific deskew enable configuration
     * @return 1 if deskew should be enabled, 0 if disabled, -1 if not configured
     */
    int getDeskewEnabled() const;

    /**
     * @brief Get the RGB FSYNC output high time the ADSD3500 should drive
     * @return High time in microseconds, -1 if the SDK leaves FSYNC alone
     */
    int getRgbFsyncHighTimeUs() const;

    /**
     * @brief Whether the module carries an RGBD calibration (0x30) to read
     * @return false where the read is known to fail (GMSL3 module)
     */
    bool hasChipRgbdCalibration() const;

    /**
     * @brief Where the RGB camera puts its GW5 embedded data in each buffer
     * @return 0 = not delivered, 1 = line before the image, 2 = line after
     */
    int getRgbEmbeddedDataLocation() const;

    /**
     * @brief ToF frame rotation direction used when rotation is enabled
     * @return true for 90 deg counter-clockwise (GMSL3), false for clockwise
     */
    bool isToFRotationCCW() const;

    /**
     * @brief Default for rgbRotate180 when the camera JSON does not set it
     * @return true if RGB frames are rotated 180 deg by default (GMSL3)
     */
    bool rgbRotate180ByDefault() const;

    /**
     * @brief Configure media pipeline for frame capture (platform-specific)
     * @param[in] videoDevice Video device path (e.g., /dev/video0)
     * @param[in] width Frame width
     * @param[in] height Frame height (total including all planes)
     * @param[in] bitDepth Pixel bit depth (8 or 12)
     * @return Status::OK on success, error otherwise
     */
    Status configureMediaPipeline(const std::string &videoDevice, int width,
                                  int height, int bitDepth);

    /**
     * @brief Get platform-specific V4L2 control ID for chip configuration
     * @return V4L2 control ID value
     */
    uint32_t getV4L2ChipConfigControlId() const;

    /**
     * @brief Get platform-specific V4L2 control ID for mode setting
     * @return V4L2 control ID value
     */
    uint32_t getV4L2ModeControlId() const;

    /**
     * @brief Get platform-specific V4L2 control ID for AB averaging
     * @return V4L2 control ID value
     */
    uint32_t getV4L2AbAvgControlId() const;

    /**
     * @brief Get platform-specific V4L2 control ID for depth enable
     * @return V4L2 control ID value
     */
    uint32_t getV4L2DepthEnControlId() const;

    /**
     * @brief Get platform-specific V4L2 control ID for phase depth bits
     * @return V4L2 control ID value
     */
    uint32_t getV4L2PhaseDepthBitsControlId() const;

    /**
     * @brief Get platform-specific V4L2 control ID for AB bits
     * @return V4L2 control ID value
     */
    uint32_t getV4L2AbBitsControlId() const;

    /**
     * @brief Get platform-specific V4L2 control ID for confidence bits
     * @return V4L2 control ID value
     */
    uint32_t getV4L2ConfidenceBitsControlId() const;

    /**
     * @brief Get platform-specific V4L2 pixel format for 8-bit mode
     * @return V4L2 pixel format (e.g., V4L2_PIX_FMT_SRGGB8 or V4L2_PIX_FMT_SBGGR8)
     */
    uint32_t getV4L2PixelFormat8bit() const;

    /**
     * @brief Get platform-specific buffer size adjustment
     * @param[in] widthInBytes Frame width in bytes
     * @param[in] heightInBytes Frame height in bytes
     * @return Calculated buffer size with platform-specific adjustments
     */
    size_t calculateBufferSize(int widthInBytes, int heightInBytes) const;

    /**
     * @brief Reset the ToF sensor via GPIO
     * @param[in] waitForInterrupt If true, wait for sensor interrupt callback
     * @param[in,out] resetDone Pointer to flag set by interrupt handler when reset completes
     * @param[in] timeoutSeconds Maximum seconds to wait for interrupt (default: 2)
     * @return Status::OK on success, error status otherwise
     * @note Platform-specific implementation (RPI/NVIDIA/NXP)
     */
    Status resetSensor(bool waitForInterrupt = false, bool *resetDone = nullptr,
                       int timeoutSeconds = 2);

    /**
     * @brief Get singleton instance of Platform
     * @return Reference to the global Platform instance
     */
    static Platform &getInstance();

  private:
    std::string getVersionOfComponent(const std::string &component) const;

    Status parseMediaPipeline(const std::string &mediaDevice,
                              std::string &devPath, std::string &subdevPath,
                              std::string &deviceName);
};

} // namespace platform
} // namespace aditof

#endif // PLATFORM_IMPL_H
