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
#include "adsd3500_controller.h"
#include "../hardware/adsd3500_registers.h"
#include <aditof/adsd3500_hardware_interface.h>
#include <aditof/log.h>
#include <cassert>
#include <chrono>
#include <sstream>
#include <thread>

namespace aditof {

Adsd3500Controller::Adsd3500Controller(
    std::shared_ptr<DepthSensorInterface> depthSensor)
    : m_depthSensor(depthSensor), m_adsd3500Hardware(nullptr) {

    m_adsd3500Hardware =
        std::dynamic_pointer_cast<Adsd3500HardwareInterface>(depthSensor);

    if (!m_adsd3500Hardware) {
        LOG(WARNING) << "ADSD3500 hardware interface not available (playback "
                        "mode or unsupported sensor)";
    }
}

// ========== Firmware Management ==========
Status Adsd3500Controller::getFirmwareVersion(std::string &fwVersion,
                                              std::string &fwHash) {
    Status status = Status::OK;

    if (!m_adsd3500Hardware) {
        LOG(ERROR) << "ADSD3500 hardware interface not available";
        return Status::UNAVAILABLE;
    }

    uint8_t fwData[44] = {0};
    fwData[0] = uint8_t(1);

    status = m_adsd3500Hardware->adsd3500_read_payload_cmd(0x05, fwData, 44);
    if (status != Status::OK) {
        LOG(WARNING) << "Failed to read firmware version from ADSD3500";
        return status;
    }

    uint8_t fwVersionArray[4];
    for (int i = 0; i < 4; i++) {
        fwVersionArray[i] = fwData[i];
    }

    std::ostringstream oss;
    oss << static_cast<int>(fwVersionArray[0]) << "."
        << static_cast<int>(fwVersionArray[1]) << "."
        << static_cast<int>(fwVersionArray[2]) << "."
        << static_cast<int>(fwVersionArray[3]);
    fwVersion = oss.str();

    fwHash = std::string(reinterpret_cast<char *>(&fwData[4]), 40);

    return status;
}

// ========== Toggle and Sync Control ==========
Status Adsd3500Controller::setToggleMode(int mode) {
    Status status = Status::OK;

    /*mode = 2: adsd3500 fsync does not automatically toggle - Pin set as input (Slave)*/
    /*mode = 1: adsd3500 fsync automatically toggles at user specified framerate*/
    /*mode = 0: adsd3500 fsync does not automatically toggle*/

    status = m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_FSYNC_TOGGLE_MODE, mode);
    if (status != Status::OK) {
        LOG(ERROR) << "Unable to set FSYNC Toggle mode!";
    }

    return status;
}

Status Adsd3500Controller::toggleFsync() {
    Status status = m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_FSYNC_TOGGLE, 0x0000);
    if (status != Status::OK) {
        LOG(ERROR) << "Unable to Toggle FSYNC!";
    }
    return status;
}

// ========== Threshold Configuration ==========
Status Adsd3500Controller::setABinvalidationThreshold(int threshold) {
    return m_adsd3500Hardware->adsd3500_write_cmd(ADSD3500_REG_AB_THRESHOLD_SET,
                                                  threshold);
}

Status Adsd3500Controller::getABinvalidationThreshold(int &threshold) {
    threshold = 0;
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_AB_THRESHOLD_GET,
        reinterpret_cast<uint16_t *>(&threshold));
}

Status Adsd3500Controller::setConfidenceThreshold(int threshold) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_CONFIDENCE_THRESHOLD_SET, threshold);
}

Status Adsd3500Controller::getConfidenceThreshold(int &threshold) {
    threshold = 0;
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_CONFIDENCE_THRESHOLD_GET,
        reinterpret_cast<uint16_t *>(&threshold));
}

Status Adsd3500Controller::setRadialThresholdMin(int threshold) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_RADIAL_THRESHOLD_MIN_SET, threshold);
}

Status Adsd3500Controller::getRadialThresholdMin(int &threshold) {
    threshold = 0;
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_RADIAL_THRESHOLD_MIN_GET,
        reinterpret_cast<uint16_t *>(&threshold));
}

Status Adsd3500Controller::setRadialThresholdMax(int threshold) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_RADIAL_THRESHOLD_MAX_SET, threshold);
}

Status Adsd3500Controller::getRadialThresholdMax(int &threshold) {
    threshold = 0;
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_RADIAL_THRESHOLD_MAX_GET,
        reinterpret_cast<uint16_t *>(&threshold));
}

// ========== JBLF (Joint Bilateral Filter) Configuration ==========
Status Adsd3500Controller::setJBLFfilterEnableState(bool enable) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_JBLF_ENABLE_SET, enable ? uint16_t(1) : uint16_t(0));
}

Status Adsd3500Controller::getJBLFfilterEnableState(bool &enabled) {
    uint16_t enable = 0;
    Status status = m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_JBLF_ENABLE_GET, &enable);
    enabled = (enable == 1);
    return status;
}

Status Adsd3500Controller::setJBLFfilterSize(int size) {
    return m_adsd3500Hardware->adsd3500_write_cmd(ADSD3500_REG_JBLF_SIZE_SET,
                                                  size);
}

Status Adsd3500Controller::getJBLFfilterSize(int &size) {
    size = 0;
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_JBLF_SIZE_GET, reinterpret_cast<uint16_t *>(&size));
}

Status Adsd3500Controller::setJBLFMaxEdgeThreshold(uint16_t threshold) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_JBLF_MAX_EDGE_THRESHOLD, threshold);
}

Status Adsd3500Controller::setJBLFABThreshold(uint16_t threshold) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_JBLF_AB_THRESHOLD, threshold);
}

Status Adsd3500Controller::setJBLFGaussianSigma(uint16_t value) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_JBLF_GAUSSIAN_SIGMA_SET, value);
}

Status Adsd3500Controller::getJBLFGaussianSigma(uint16_t &value) {
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_JBLF_GAUSSIAN_SIGMA_GET, &value);
}

Status Adsd3500Controller::setJBLFExponentialTerm(uint16_t value) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_JBLF_EXPONENTIAL_TERM_SET, value);
}

Status Adsd3500Controller::getJBLFExponentialTerm(uint16_t &value) {
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_JBLF_EXPONENTIAL_TERM_GET, &value);
}

// ========== MIPI and Communication Settings ==========
Status Adsd3500Controller::setMIPIOutputSpeed(uint16_t speed) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_MIPI_OUTPUT_SPEED_SET, speed);
}

Status Adsd3500Controller::getMIPIOutputSpeed(uint16_t &speed) {
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_MIPI_OUTPUT_SPEED_GET, &speed);
}

Status Adsd3500Controller::setRawBypassMode(bool enable) {
    return m_adsd3500Hardware->adsd3500_write_cmd(ADSD3500_REG_RAW_BYPASS_MODE,
                                                  enable ? 1 : 0);
}

Status Adsd3500Controller::setEnableDeskewAtStreamOn(uint16_t value) {
    return m_adsd3500Hardware->adsd3500_write_cmd(ADSD3500_REG_ENABLE_DESKEW,
                                                  value);
}

Status Adsd3500Controller::setRgbFsyncOutput(uint16_t highTimeUs) {
    Status status = m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_RGB_FSYNC_CTRL, 0x0101);
    if (status != Status::OK) {
        return status;
    }
    status = m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_RGB_FSYNC_HIGH_TIME, highTimeUs);
    if (status != Status::OK) {
        return status;
    }
    return m_adsd3500Hardware->adsd3500_write_cmd(ADSD3500_REG_RGB_FSYNC_CONFIG,
                                                  0x0003);
}

// ========== VCSEL Timing ==========
Status Adsd3500Controller::setVCSELDelay(uint16_t delay) {
    return m_adsd3500Hardware->adsd3500_write_cmd(ADSD3500_REG_VCSEL_DELAY_SET,
                                                  delay);
}

Status Adsd3500Controller::getVCSELDelay(uint16_t &delay) {
    return m_adsd3500Hardware->adsd3500_read_cmd(ADSD3500_REG_VCSEL_DELAY_GET,
                                                 &delay);
}

// ========== Frame Rate Control ==========
Status Adsd3500Controller::setFrameRate(uint16_t fps) {
    if (fps == 0) {
        fps = 10;
        LOG(WARNING) << "Using a default frame rate of " << fps;
    }

    Status status = m_depthSensor->setControl("fps", std::to_string(fps));
    if (status != Status::OK) {
        LOG(ERROR) << "Failed to set frame rate to " << fps << " fps";
    } else {
        LOG(INFO) << "Frame rate set to " << fps << " fps";
    }
    return status;
}

Status Adsd3500Controller::getFrameRate(uint16_t &fps) {
    // Right after a mode switch the sensor is briefly busy and the subdev read
    // can return a stale 0. Retry with a non-zero response delay until a valid
    // value is read, so a 0 is never propagated to callers.
    Status status = Status::OK;
    for (int attempt = 0; attempt < 3; ++attempt) {
        fps = 0;
        status = m_adsd3500Hardware->adsd3500_read_cmd(
            ADSD3500_REG_FRAME_RATE_GET, &fps, 2000);
        if (status == Status::OK && fps != 0) {
            return status;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    LOG(WARNING) << "getFrameRate: sensor returned 0 after retries.";
    return status;
}

// ========== Advanced Features ==========
Status Adsd3500Controller::setEnableEdgeConfidence(uint16_t value) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_ENABLE_EDGE_CONFIDENCE, value);
}

Status Adsd3500Controller::setEnablePhaseInvalidation(uint16_t value) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_ENABLE_PHASE_INVALIDATION, value);
}

Status Adsd3500Controller::setEnableTemperatureCompensation(uint16_t value) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_ENABLE_TEMP_COMPENSATION, value);
}

Status Adsd3500Controller::getTemperatureCompensationStatus(uint16_t &value) {
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_TEMP_COMPENSATION_STATUS, &value);
}

Status Adsd3500Controller::setEnableMetadatainAB(uint16_t value) {
    return m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_ENABLE_METADATA_SET, value);
}

Status Adsd3500Controller::getEnableMetadatainAB(uint16_t &value) {
    return m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_ENABLE_METADATA_GET, &value);
}

// ========== Generic Register Access ==========
Status Adsd3500Controller::setGenericTemplate(uint16_t reg, uint16_t value) {
    return m_adsd3500Hardware->adsd3500_write_cmd(reg, value);
}

Status Adsd3500Controller::getGenericTemplate(uint16_t reg, uint16_t &value) {
    return m_adsd3500Hardware->adsd3500_read_cmd(reg, &value);
}

// ========== Status and Monitoring ==========
Status Adsd3500Controller::getStatus(int &chipStatus, int &imagerStatus) {
    return m_adsd3500Hardware->adsd3500_get_status(chipStatus, imagerStatus);
}

Status Adsd3500Controller::getImagerErrorCode(uint16_t &errcode) {
    return m_adsd3500Hardware->adsd3500_read_cmd(ADSD3500_REG_IMAGER_STATUS,
                                                 &errcode);
}

Status Adsd3500Controller::getSensorTemperature(uint16_t &tmpValue,
                                                unsigned int usDelay) {
    Status status = m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_SENSOR_TEMPERATURE, &tmpValue, usDelay);
    if (status != Status::OK) {
        LOG(WARNING) << "Failed to get sensor temperature!";
    }
    return status;
}

Status Adsd3500Controller::getLaserTemperature(uint16_t &tmpValue,
                                               unsigned int usDelay) {
    Status status = m_adsd3500Hardware->adsd3500_read_cmd(
        ADSD3500_REG_LASER_TEMPERATURE, &tmpValue, usDelay);
    if (status != Status::OK) {
        LOG(WARNING) << "Failed to get laser temperature!";
    }
    return status;
}

// ========== Calibration and Mode Management ==========
Status Adsd3500Controller::disableCCBM(bool disable) {
    uint16_t value = disable ? 1 : 0;
    Status status = m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_DISABLE_CCBM, value);
    if (status != Status::OK) {
        LOG(ERROR) << "Failed to " << (disable ? "disable" : "enable")
                   << " CCBM module";
    }
    return status;
}

Status Adsd3500Controller::isCCBMsupported(bool &supported) {
    Status status = Status::OK;

    uint16_t chipStatusReg = 0;
    status = m_adsd3500Hardware->adsd3500_read_cmd(ADSD3500_REG_CHIP_STATUS,
                                                   &chipStatusReg);
    if (status != Status::OK) {
        LOG(WARNING) << "Failed to get chip status from ADSD3500 status "
                        "register";
        return status;
    }

    supported = (chipStatusReg & ADSD3500_CHIP_STATUS_CCBM_SUPPORT_BIT) != 0;

    return status;
}

Status Adsd3500Controller::setEnableDynamicModeSwitching(bool en) {
    uint16_t value = en ? 1 : 0;
    Status status = m_adsd3500Hardware->adsd3500_write_cmd(
        ADSD3500_REG_ENABLE_DYNAMIC_MODE_SWITCHING, value);
    if (status != Status::OK) {
        LOG(WARNING) << "Failed to " << (en ? "enable" : "disable")
                     << " Dynamic Mode Switching";
    }
    return status;
}

Status Adsd3500Controller::setDynamicModeSwitchingSequence(
    const std::vector<std::pair<uint8_t, uint8_t>> &sequence) {
    Status status = Status::OK;

    // Hardware packs one nibble per frame slot into 2 sequence registers +
    // 2 repeat-count registers (4 slots each) -> 8 slots max, values 0-15.
    // Unused sequence-composition slots must be left as 0xF (terminator
    // sentinel); leaving them 0x0 makes the chip treat them as extra
    // "mode 0" entries, corrupting the program. Unused repeat-count slots
    // stay 0x0.
    if (sequence.size() > 8) {
        LOG(ERROR) << "Dynamic Mode Switching sequence too long (max 8 pairs)";
        return Status::INVALID_ARGUMENT;
    }

    uint16_t modeSeqReg[2] = {0xFFFF, 0xFFFF};
    uint16_t repeatCountReg[2] = {0, 0};
    for (size_t i = 0; i < sequence.size(); i++) {
        if (sequence[i].first > 0xF || sequence[i].second > 0xF) {
            LOG(ERROR) << "Dynamic Mode Switching mode/repeat value must fit "
                          "in a nibble (0-15)";
            return Status::INVALID_ARGUMENT;
        }
        size_t regIndex = i / 4;
        unsigned int shift = static_cast<unsigned int>((i % 4) * 4);
        modeSeqReg[regIndex] &= ~(static_cast<uint16_t>(0xF) << shift);
        modeSeqReg[regIndex] |= static_cast<uint16_t>(sequence[i].first & 0xF)
                                << shift;
        repeatCountReg[regIndex] |=
            static_cast<uint16_t>(sequence[i].second & 0xF) << shift;
    }

    status = m_adsd3500Hardware->adsd3500_write_cmd(ADSD3500_REG_DMS_SEQUENCE_0,
                                                    modeSeqReg[0]);
    if (status == Status::OK) {
        status = m_adsd3500Hardware->adsd3500_write_cmd(
            ADSD3500_REG_DMS_SEQUENCE_1, modeSeqReg[1]);
    }
    if (status == Status::OK) {
        status = m_adsd3500Hardware->adsd3500_write_cmd(
            ADSD3500_REG_DMS_REPEAT_COUNT_0, repeatCountReg[0]);
    }
    if (status == Status::OK) {
        status = m_adsd3500Hardware->adsd3500_write_cmd(
            ADSD3500_REG_DMS_REPEAT_COUNT_1, repeatCountReg[1]);
    }
    if (status != Status::OK) {
        LOG(WARNING) << "Failed to set Dynamic Mode Switching sequence";
    }

    return status;
}

} // namespace aditof
