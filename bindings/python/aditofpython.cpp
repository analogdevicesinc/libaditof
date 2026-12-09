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
#include "pybind11/functional.h"
#include "pybind11/numpy.h"
#include "pybind11/pybind11.h"
#include "pybind11/stl.h"

#include <aditof/aditof.h>
#include <aditof/adsd3500_hardware_interface.h>
#include <aditof/playback_interface.h>
#include <aditof/recordable_interface.h>
#include <aditof/rgbd_coregistration.h>
#include <aditof/version-kit.h>
#if defined(_MSC_VER)
#include <BaseTsd.h>
typedef SSIZE_T ssize_t;
#endif

namespace py = pybind11;

PYBIND11_MODULE(aditofpython, m) {

    m.doc() = "ADI Time Of Flight python extensions";

    // General declarations

    py::enum_<aditof::Status>(m, "Status")
        .value("Ok", aditof::Status::OK)
        .value("Busy", aditof::Status::BUSY)
        .value("Unreachable", aditof::Status::UNREACHABLE)
        .value("InvalidArgument", aditof::Status::INVALID_ARGUMENT)
        .value("Unavailable", aditof::Status::UNAVAILABLE)
        .value("GenericError", aditof::Status::GENERIC_ERROR);

    py::enum_<aditof::Adsd3500Status>(m, "Adsd3500Status")
        .value("OK", aditof::Adsd3500Status::OK)
        .value("Invalid_Mode", aditof::Adsd3500Status::INVALID_MODE)
        .value("Invalid_JBLF_Filter_Size",
               aditof::Adsd3500Status::INVALID_JBLF_FILTER_SIZE)
        .value("Unsupported_Command",
               aditof::Adsd3500Status::UNSUPPORTED_COMMAND)
        .value("Invalid_Memory_Region",
               aditof::Adsd3500Status::INVALID_MEMORY_REGION)
        .value("Invalid_Firmware_Crc",
               aditof::Adsd3500Status::INVALID_FIRMWARE_CRC)
        .value("Invalid_Imager", aditof::Adsd3500Status::INVALID_IMAGER)
        .value("Invalid_Ccb", aditof::Adsd3500Status::INVALID_CCB)
        .value("Flash_Header_Parse_Error",
               aditof::Adsd3500Status::FLASH_HEADER_PARSE_ERROR)
        .value("Flash_File_Parse_Error",
               aditof::Adsd3500Status::FLASH_FILE_PARSE_ERROR)
        .value("Spim_Error", aditof::Adsd3500Status::SPIM_ERROR)
        .value("Invalid_Chipid", aditof::Adsd3500Status::INVALID_CHIPID)
        .value("Imager_Communication_Error",
               aditof::Adsd3500Status::IMAGER_COMMUNICATION_ERROR)
        .value("Imager_Boot_Failure",
               aditof::Adsd3500Status::IMAGER_BOOT_FAILURE)
        .value("Firmware_Update_Complete",
               aditof::Adsd3500Status::FIRMWARE_UPDATE_COMPLETE)
        .value("Nvm_Write_Complete", aditof::Adsd3500Status::NVM_WRITE_COMPLETE)
        .value("Imager_Error", aditof::Adsd3500Status::IMAGER_ERROR)
        .value("Timeout_Error", aditof::Adsd3500Status::TIMEOUT_ERROR)
        .value("Dynamic_Mode_Switching_Not_Enabled",
               aditof::Adsd3500Status::DYNAMIC_MODE_SWITCHING_NOT_ENABLED)
        .value("Invalid_Dynamic_Mode_Compositions",
               aditof::Adsd3500Status::INVALID_DYNAMIC_MODE_COMPOSITIONS)
        .value("Invalid_Phase_Invalid_Value",
               aditof::Adsd3500Status::INVALID_PHASE_INVALID_VALUE)
        .value("CCB_Write_Complete", aditof::Adsd3500Status::CCB_WRITE_COMPLETE)
        .value("Invalid_CCB_Write_CRC",
               aditof::Adsd3500Status::INVALID_CCB_WRITE_CRC)
        .value("CFG_Write_Complete", aditof::Adsd3500Status::CFG_WRITE_COMPLETE)
        .value("Invalid_CFG_Write_CRC",
               aditof::Adsd3500Status::INVALID_CFG_WRITE_CRC)
        .value("Init_FW_Write_Complete",
               aditof::Adsd3500Status::INIT_FW_WRITE_COMPLETE)
        .value("Invalid_Init_FW_Write_CRC",
               aditof::Adsd3500Status::INVALID_INIT_FW_WRITE_CRC)
        .value("Invalid_Bin_Size", aditof::Adsd3500Status::INVALID_BIN_SIZE)
        .value("ACK_Error", aditof::Adsd3500Status::ACK_ERROR)
        .value("Flash_Status_Chunk_Already_Found",
               aditof::Adsd3500Status::FLASH_STATUS_CHUNK_ALREADY_FOUND)
        .value("Invalid_INI_Update_In_PCM_Mode",
               aditof::Adsd3500Status::INVALID_INI_UPDATE_IN_PCM_MODE)
        .value("Unsupported_Mode_INI_Read",
               aditof::Adsd3500Status::UNSUPPORTED_MODE_INI_READ)
        .value("Second_Adsd3500_Boot_Failure",
               aditof::Adsd3500Status::SECOND_ADSD3500_BOOT_FAILURE)
        .value("Imager_Stream_Off", aditof::Adsd3500Status::IMAGER_STREAM_OFF)
        .value("Unknown_Error_Id", aditof::Adsd3500Status::UNKNOWN_ERROR_ID);

    // Frame declarations

    py::class_<aditof::FrameDataDetails>(m, "FrameDataDetails")
        .def(py::init<>())
        .def_readwrite("type", &aditof::FrameDataDetails::type)
        .def_readwrite("width", &aditof::FrameDataDetails::width)
        .def_readwrite("height", &aditof::FrameDataDetails::height)
        .def_readwrite("subelementSize",
                       &aditof::FrameDataDetails::subelementSize)
        .def_readwrite("subelementsPerElement",
                       &aditof::FrameDataDetails::subelementsPerElement)
        .def_readwrite("bytesCount", &aditof::FrameDataDetails::bytesCount);

    py::class_<aditof::FrameDetails>(m, "FrameDetails")
        .def(py::init<>())
        .def_readwrite("type", &aditof::FrameDetails::type)
        .def_readwrite("dataDetails", &aditof::FrameDetails::dataDetails)
        .def_readwrite("cameraMode", &aditof::FrameDetails::cameraMode)
        .def_readwrite("width", &aditof::FrameDetails::width)
        .def_readwrite("height", &aditof::FrameDetails::height)
        .def_readwrite("totalCaptures", &aditof::FrameDetails::totalCaptures)
        .def_readwrite("passiveIRCaptured",
                       &aditof::FrameDetails::passiveIRCaptured);

    py::class_<aditof::Metadata>(m, "Metadata")
        .def(py::init<>())
        .def_readwrite("width", &aditof::Metadata::width)
        .def_readwrite("height", &aditof::Metadata::height)
        .def_readwrite("outputConfiguration",
                       &aditof::Metadata::outputConfiguration)
        .def_readwrite("bitsInDepth", &aditof::Metadata::bitsInDepth)
        .def_readwrite("bitsInAb", &aditof::Metadata::bitsInAb)
        .def_readwrite("bitsInConfidence", &aditof::Metadata::bitsInConfidence)
        .def_readwrite("invalidPhaseValue",
                       &aditof::Metadata::invalidPhaseValue)
        .def_readwrite("frequencyIndex", &aditof::Metadata::frequencyIndex)
        .def_readwrite("abFrequencyIndex", &aditof::Metadata::abFrequencyIndex)
        .def_readwrite("frameNumber", &aditof::Metadata::frameNumber)
        .def_readwrite("imagerMode", &aditof::Metadata::imagerMode)
        .def_readwrite("numberOfPhases", &aditof::Metadata::numberOfPhases)
        .def_readwrite("numberOfFrequencies",
                       &aditof::Metadata::numberOfFrequencies)
        .def_readwrite("xyzEnabled", &aditof::Metadata::xyzEnabled)
        .def_readwrite("elapsedTimeFractionalValue",
                       &aditof::Metadata::elapsedTimeFractionalValue)
        .def_readwrite("elapsedTimeSecondsValue",
                       &aditof::Metadata::elapsedTimeSecondsValue)
        .def_readwrite("elapsedTimeSecondsValue",
                       &aditof::Metadata::elapsedTimeSecondsValue)
        .def_readwrite("sensorTemperature",
                       &aditof::Metadata::sensorTemperature)
        .def_readwrite("laserTemperature", &aditof::Metadata::laserTemperature);

    // Camera declarations

    py::enum_<aditof::ConnectionType>(m, "ConnectionType")
        .value("Network", aditof::ConnectionType::NETWORK)
        .value("OnTarget", aditof::ConnectionType::ON_TARGET)
        .value("Offline", aditof::ConnectionType::OFFLINE);

    py::enum_<aditof::ImagerType>(m, "ImagerType")
        .value("UNSET", aditof::ImagerType::UNSET)
        .value("ADSD3100", aditof::ImagerType::ADSD3100)
        .value("ADSD3030", aditof::ImagerType::ADSD3030)
        .value("ADTF3080", aditof::ImagerType::ADTF3080)
        .value("ADTF3066", aditof::ImagerType::ADTF3066);

    // xyz_color status (A byte)

    py::enum_<aditof::XYZColorStatus>(m, "XYZColorStatus")
        .value("NoDepth", aditof::XYZColorStatus::NoDepth)
        .value("OutOfView", aditof::XYZColorStatus::OutOfView)
        .value("Occluded", aditof::XYZColorStatus::Occluded)
        .value("NoColor", aditof::XYZColorStatus::NoColor)
        .value("Valid", aditof::XYZColorStatus::Valid);

    py::enum_<aditof::ModeFusionMethod>(m, "ModeFusionMethod")
        .value("None_", aditof::ModeFusionMethod::None)
        .value("SrLr", aditof::ModeFusionMethod::SrLr)
        .value("LrInvalidation", aditof::ModeFusionMethod::LrInvalidation)
        .value("TwoLrFrames", aditof::ModeFusionMethod::TwoLrFrames);

    py::enum_<aditof::DepthAlgorithm>(m, "DepthAlgorithm")
        .value("None_", aditof::DepthAlgorithm::None)
        .value("ModeFusion", aditof::DepthAlgorithm::ModeFusion)
        .value("LensScatter", aditof::DepthAlgorithm::LensScatter);

    py::enum_<aditof::LensScatterBackend>(m, "LensScatterBackend")
        .value("Auto", aditof::LensScatterBackend::Auto)
        .value("Neon", aditof::LensScatterBackend::Neon)
        .value("Cuda", aditof::LensScatterBackend::Cuda);

    m.def("isLongRangeMode", &aditof::isLongRangeMode, py::arg("imager"),
          py::arg("mode"), py::arg("numberOfFrequencies"),
          py::arg("processModeFlag") = 0);
    m.def("isShortRangeMode", &aditof::isShortRangeMode, py::arg("imager"),
          py::arg("mode"), py::arg("numberOfFrequencies"),
          py::arg("processModeFlag") = 0);

    py::class_<aditof::ModeFusionConfig>(m, "ModeFusionConfig")
        .def(py::init<>())
        .def_readwrite("method", &aditof::ModeFusionConfig::method)
        .def_readwrite("firstMode", &aditof::ModeFusionConfig::firstMode)
        .def_readwrite("secondMode", &aditof::ModeFusionConfig::secondMode);

    py::class_<aditof::IntrinsicParameters>(m, "IntrinsicParameters")
        .def(py::init<>())
        .def_readwrite("fx", &aditof::IntrinsicParameters::fx)
        .def_readwrite("fy", &aditof::IntrinsicParameters::fy)
        .def_readwrite("cx", &aditof::IntrinsicParameters::cx)
        .def_readwrite("cy", &aditof::IntrinsicParameters::cy)
        .def_readwrite("codx", &aditof::IntrinsicParameters::codx)
        .def_readwrite("cody", &aditof::IntrinsicParameters::cody)
        .def_readwrite("k1", &aditof::IntrinsicParameters::k1)
        .def_readwrite("k2", &aditof::IntrinsicParameters::k2)
        .def_readwrite("k3", &aditof::IntrinsicParameters::k3)
        .def_readwrite("k4", &aditof::IntrinsicParameters::k4)
        .def_readwrite("k5", &aditof::IntrinsicParameters::k5)
        .def_readwrite("k6", &aditof::IntrinsicParameters::k6)
        .def_readwrite("p2", &aditof::IntrinsicParameters::p2)
        .def_readwrite("p1", &aditof::IntrinsicParameters::p1);

    py::class_<aditof::CameraDetails>(m, "CameraDetails")
        .def(py::init<>())
        .def_readwrite("cameraId", &aditof::CameraDetails::cameraId)
        .def_readwrite("mode", &aditof::CameraDetails::mode)
        .def_readwrite("frameType", &aditof::CameraDetails::frameType)
        .def_readwrite("connection", &aditof::CameraDetails::connection)
        .def_readwrite("intrinsics", &aditof::CameraDetails::intrinsics)
        .def_readwrite("uBootVersion", &aditof::CameraDetails::uBootVersion)
        .def_readwrite("kernelVersion", &aditof::CameraDetails::kernelVersion)
        .def_readwrite("sdCardImageVersion",
                       &aditof::CameraDetails::sdCardImageVersion)
        .def_readwrite("serialNumber", &aditof::CameraDetails::serialNumber);

    // Sensors declarations

    py::class_<aditof::SensorDetails>(m, "SensorDetails")
        .def(py::init<>())
        .def_readwrite("id", &aditof::SensorDetails::id)
        .def_readwrite("connectionType",
                       &aditof::SensorDetails::connectionType);

    py::class_<aditof::DriverConfiguration>(m, "DriverConfiguration")
        .def(py::init<>())
        .def_readwrite("depthBits", &aditof::DriverConfiguration::depthBits)
        .def_readwrite("abBits", &aditof::DriverConfiguration::abBits)
        .def_readwrite("confBits", &aditof::DriverConfiguration::confBits)
        .def_readwrite("pixelFormat", &aditof::DriverConfiguration::pixelFormat)
        .def_readwrite("driverWidth", &aditof::DriverConfiguration::driverWidth)
        .def_readwrite("driverHeigth",
                       &aditof::DriverConfiguration::driverHeigth)
        .def_readwrite("pixelFromatIndex",
                       &aditof::DriverConfiguration::pixelFormatIndex);

    py::class_<aditof::DepthSensorModeDetails>(m, "DepthSensorModeDetails")
        .def(py::init<>())
        .def_readwrite("numberOfFrequencies",
                       &aditof::DepthSensorModeDetails::numberOfFrequencies)
        .def_readwrite("numberOfPhases",
                       &aditof::DepthSensorModeDetails::numberOfPhases)
        .def_readwrite("frameContent",
                       &aditof::DepthSensorModeDetails::frameContent)
        .def_readwrite("modeNumber",
                       &aditof::DepthSensorModeDetails::modeNumber)
        .def_readwrite("pixelFormatIndex",
                       &aditof::DepthSensorModeDetails::pixelFormatIndex)
        .def_readwrite("frameWidthInBytes",
                       &aditof::DepthSensorModeDetails::frameWidthInBytes)
        .def_readwrite("frameHeightInBytes",
                       &aditof::DepthSensorModeDetails::frameHeightInBytes)
        .def_readwrite("baseResolutionWidth",
                       &aditof::DepthSensorModeDetails::baseResolutionWidth)
        .def_readwrite("baseResolutionHeight",
                       &aditof::DepthSensorModeDetails::baseResolutionHeight)
        .def_readwrite("metadataSize",
                       &aditof::DepthSensorModeDetails::metadataSize)
        .def_readwrite("isPCM", &aditof::DepthSensorModeDetails::isPCM)
        .def_readwrite("processModeFlag",
                       &aditof::DepthSensorModeDetails::processModeFlag)
        .def_readwrite("driverConfiguration",
                       &aditof::DepthSensorModeDetails::driverConfiguration);

    // Helpers

    struct frameData {
        void *pData;
        aditof::FrameDataDetails details;
    };

    py::class_<frameData>(m, "frameData", py::buffer_protocol())
        .def(py::init<>())
        .def_buffer([](const frameData &f) -> py::buffer_info {
            int nbDimensions =
                2 + (f.details.subelementsPerElement > 1 ? 1 : 0);
            // 2D configuration
            std::vector<ssize_t> shape = {
                static_cast<py::ssize_t>(f.details.height),
                static_cast<py::ssize_t>(f.details.width)};
            std::vector<ssize_t> strides = {
                static_cast<py::ssize_t>(f.details.subelementSize *
                                         f.details.subelementsPerElement *
                                         f.details.width),
                static_cast<py::ssize_t>(f.details.subelementSize *
                                         f.details.subelementsPerElement)};

            // Additions for a 3D configuration
            if (nbDimensions == 3) {
                shape.emplace_back(
                    static_cast<py::ssize_t>(f.details.subelementsPerElement));
                strides.emplace_back(
                    static_cast<py::ssize_t>(f.details.subelementSize));
            }

            std::string format;
            if (f.details.subelementSize == 1) {
                format = "B";
            } else if (f.details.subelementSize == 2) {
                format = "H";
            } else {
                format = "f"; // float for MP confidence frames
            }

            return py::buffer_info(
                f.pData, static_cast<py::ssize_t>(f.details.subelementSize),
                format, nbDimensions, shape, strides);
        });

    // ADI Time of Flight API

    // System
    py::class_<aditof::System>(m, "System")
        .def(py::init<>())
        .def(
            "getCameraList",
            [](aditof::System &system, py::list cameras, py::str ip) {
                std::vector<std::shared_ptr<aditof::Camera>> cameraList;
                aditof::Status status = system.getCameraList(cameraList, ip);

                for (const auto &cam : cameraList) {
                    cameras.append(cam);
                }

                return status;
            },
            py::arg("cameras"), py::arg("ip"))
        .def(
            "getCameraList",
            [](aditof::System &system, py::list cameras) {
                std::vector<std::shared_ptr<aditof::Camera>> cameraList;
                aditof::Status status = system.getCameraList(cameraList);

                for (const auto &cam : cameraList) {
                    cameras.append(cam);
                }

                return status;
            },
            py::arg("cameras"));

    // Camera
    py::class_<aditof::Camera, std::shared_ptr<aditof::Camera>>(m, "Camera")
        .def("initialize", &aditof::Camera::initialize,
             py::arg("configFilepath") = "")
        .def("start", &aditof::Camera::start)
        .def("stop", &aditof::Camera::stop)
        .def("startRecording", &aditof::Camera::startRecording,
             py::arg("file_path"), "Start recording to the given file path.")
        .def("stopRecording", &aditof::Camera::stopRecording, "Stop recording.")
        .def("setPlaybackFile", &aditof::Camera::setPlaybackFile,
             py::arg("file_path"), "Start playback from the given file path.")
        .def(
            "getAvailableControls",
            [](const aditof::Camera &camera, py::list modes) {
                std::vector<std::string> modeList;
                aditof::Status status = camera.getAvailableControls(modeList);

                for (const auto &mode : modeList)
                    modes.append(mode);

                return status;
            },
            py::arg("availableModes"))
        .def("setMode", &aditof::Camera::setMode, py::arg("mode"))
        .def(
            "getAvailableModes",
            [](const aditof::Camera &camera, py::list modes) {
                std::vector<std::uint8_t> modeList;
                aditof::Status status = camera.getAvailableModes(modeList);

                for (const auto &mode : modeList)
                    modes.append(mode);

                return status;
            },
            py::arg("availableModes"))
        .def("getFrameProcessParams",
             [](aditof::Camera &camera) {
                 std::map<std::string, std::string> cppParams;
                 aditof::Status status =
                     camera.getFrameProcessParams(cppParams);

                 py::dict pyParams;
                 for (const auto &pair : cppParams) {
                     pyParams[py::str(pair.first)] = py::str(pair.second);
                 }

                 return std::make_pair(status, pyParams);
             })
        .def(
            "setFrameProcessParams",
            [](aditof::Camera &camera, py::dict params, int32_t mode) {
                std::map<std::string, std::string> cppParams;

                for (std::pair<py::handle, py::handle> item : params) {
                    auto key = item.first.cast<std::string>();
                    auto value = item.second.cast<std::string>();
                    cppParams[key] = value;
                }

                return camera.setFrameProcessParams(cppParams, mode);
            },
            py::arg("params"), py::arg("mode"))
        .def("requestFrame", &aditof::Camera::requestFrame, py::arg("frame"),
             py::arg("index") = 0, "Request a frame by index (default = 0)")
        .def("getDetails", &aditof::Camera::getDetails, py::arg("details"))
        .def(
            "getAvailableControls",
            [](const aditof::Camera &camera, py::list controls) {
                std::vector<std::string> controlsList;
                aditof::Status status =
                    camera.getAvailableControls(controlsList);

                for (const auto &control : controlsList)
                    controls.append(control);

                return status;
            },
            py::arg("controls"))
        .def("setControl", &aditof::Camera::setControl, py::arg("control"),
             py::arg("value"))
        .def("getControl", &aditof::Camera::getControl, py::arg("control"),
             py::arg("value"))
        .def("getSensor", &aditof::Camera::getSensor)
        .def("enableXYZframe", &aditof::Camera::enableXYZframe,
             py::arg("enable"))
        .def("saveModuleCFG", &aditof::Camera::saveModuleCFG,
             py::arg("filepath"))
        .def("saveModuleCCB", &aditof::Camera::saveModuleCCB,
             py::arg("filepath"))
        .def("enableDepthCompute", &aditof::Camera::enableDepthCompute,
             py::arg("enable"))
        .def("saveDepthParamsToJsonFile",
             &aditof::Camera::saveDepthParamsToJsonFile,
             py::arg("savePathFile"))
        .def("loadDepthParamsFromJsonFile",
             &aditof::Camera::loadDepthParamsFromJsonFile,
             py::arg("loadPathFile"), py::arg("mode"))
        .def("adsd3500SetToggleMode", &aditof::Camera::adsd3500SetToggleMode,
             py::arg("mode"))
        .def("adsd3500ToggleFsync", &aditof::Camera::adsd3500ToggleFsync)
        .def("adsd3500SetABinvalidationThreshold",
             &aditof::Camera::adsd3500SetABinvalidationThreshold,
             py::arg("threshold"))
        .def("adsd3500GetABinvalidationThreshold",
             [](aditof::Camera &camera) {
                 int threshold;
                 aditof::Status status =
                     camera.adsd3500GetABinvalidationThreshold(threshold);
                 return std::make_pair(status, threshold);
             })
        .def("adsd3500SetConfidenceThreshold",
             &aditof::Camera::adsd3500SetConfidenceThreshold,
             py::arg("threshold"))
        .def("adsd3500GetConfidenceThreshold",
             [](aditof::Camera &camera) {
                 int threshold;
                 aditof::Status status =
                     camera.adsd3500GetConfidenceThreshold(threshold);
                 return std::make_pair(status, threshold);
             })
        .def("adsd3500SetJBLFfilterEnableState",
             &aditof::Camera::adsd3500SetJBLFfilterEnableState,
             py::arg("enable"))
        .def("adsd3500GetJBLFfilterEnableState",
             [](aditof::Camera &camera) {
                 bool enableState;
                 aditof::Status status =
                     camera.adsd3500GetJBLFfilterEnableState(enableState);
                 return std::make_pair(status, enableState);
             })
        .def("adsd3500SetJBLFfilterSize",
             &aditof::Camera::adsd3500SetJBLFfilterSize, py::arg("size"))
        .def("adsd3500GetJBLFfilterSize",
             [](aditof::Camera &camera) {
                 int size;
                 aditof::Status status = camera.adsd3500GetJBLFfilterSize(size);
                 return std::make_pair(status, size);
             })
        .def("adsd3500SetRadialThresholdMin",
             &aditof::Camera::adsd3500SetRadialThresholdMin,
             py::arg("threshold"))
        .def("adsd3500GetRadialThresholdMin",
             [](aditof::Camera &camera) {
                 int threshold;
                 aditof::Status status =
                     camera.adsd3500GetRadialThresholdMin(threshold);
                 return std::make_pair(status, threshold);
             })
        .def("adsd3500SetRadialThresholdMax",
             &aditof::Camera::adsd3500SetRadialThresholdMax,
             py::arg("threshold"))
        .def("adsd3500GetRadialThresholdMax",
             [](aditof::Camera &camera) {
                 int threshold;
                 aditof::Status status =
                     camera.adsd3500GetRadialThresholdMax(threshold);
                 return std::make_pair(status, threshold);
             })
        .def("adsd3500GetSensorTemperature",
             [](aditof::Camera &camera) {
                 uint16_t tmpValue;
                 aditof::Status status =
                     camera.adsd3500GetSensorTemperature(tmpValue);
                 return std::make_pair(status, tmpValue);
             })
        .def("adsd3500GetLaserTemperature",
             [](aditof::Camera &camera) {
                 uint16_t tmpValue;
                 aditof::Status status =
                     camera.adsd3500GetLaserTemperature(tmpValue);
                 return std::make_pair(status, tmpValue);
             })
        .def(
            "adsd3500GetFirmwareVersion",
            [](aditof::Camera &camera, std::string fwVersion,
               std::string fwHash) {
                aditof::Status status =
                    camera.adsd3500GetFirmwareVersion(fwVersion, fwHash);
                return std::make_tuple(status, fwVersion, fwHash);
            },
            py::arg("fwVersion"), py::arg("fwHash"))
        .def("adsd3500SetMIPIOutputSpeed",
             &aditof::Camera::adsd3500SetMIPIOutputSpeed, py::arg("speed"))
        .def("adsd3500SetEnableDeskewAtStreamOn",
             &aditof::Camera::adsd3500SetEnableDeskewAtStreamOn,
             py::arg("deskewEnable"))
        .def("adsd3500GetMIPIOutputSpeed",
             [](aditof::Camera &camera) {
                 uint16_t speed;
                 aditof::Status status =
                     camera.adsd3500GetMIPIOutputSpeed(speed);
                 return std::make_pair(status, speed);
             })
        .def("adsd3500GetImagerErrorCode",
             [](aditof::Camera &camera) {
                 uint16_t errcode;
                 aditof::Status status =
                     camera.adsd3500GetImagerErrorCode(errcode);
                 return std::make_pair(status, errcode);
             })
        .def("adsd3500SetVCSELDelay", &aditof::Camera::adsd3500SetVCSELDelay,
             py::arg("delay"))
        .def("adsd3500GetVCSELDelay",
             [](aditof::Camera &camera) {
                 uint16_t delay;
                 aditof::Status status = camera.adsd3500GetVCSELDelay(delay);
                 return std::make_pair(status, delay);
             })
        .def("adsd3500SetJBLFMaxEdgeThreshold",
             &aditof::Camera::adsd3500SetJBLFMaxEdgeThreshold,
             py::arg("threshold"))
        .def("adsd3500SetJBLFABThreshold",
             &aditof::Camera::adsd3500SetJBLFABThreshold, py::arg("threshold"))
        .def("adsd3500SetJBLFGaussianSigma",
             &aditof::Camera::adsd3500SetJBLFGaussianSigma, py::arg("value"))
        .def("adsd3500GetJBLFGaussianSigma",
             [](aditof::Camera &camera) {
                 uint16_t value;
                 aditof::Status status =
                     camera.adsd3500GetJBLFGaussianSigma(value);
                 return std::make_pair(status, value);
             })
        .def("adsd3500SetJBLFExponentialTerm",
             &aditof::Camera::adsd3500SetJBLFExponentialTerm, py::arg("value"))
        .def("adsd3500GetJBLFExponentialTerm",
             [](aditof::Camera &camera) {
                 uint16_t value;
                 aditof::Status status =
                     camera.adsd3500GetJBLFExponentialTerm(value);
                 return std::make_pair(status, value);
             })
        .def("adsd3500SetFrameRate", &aditof::Camera::adsd3500SetFrameRate,
             py::arg("value"))
        .def("adsd3500GetFrameRate",
             [](aditof::Camera &camera) {
                 uint16_t framerate;
                 aditof::Status status = camera.adsd3500GetFrameRate(framerate);
                 return std::make_pair(status, framerate);
             })
        .def("adsd3500SetEnableEdgeConfidence",
             &aditof::Camera::adsd3500SetEnableEdgeConfidence, py::arg("value"))
        .def("adsd3500GetTemperatureCompensationStatus",
             [](aditof::Camera &camera) {
                 uint16_t value;
                 aditof::Status status =
                     camera.adsd3500GetTemperatureCompensationStatus(value);
                 return std::make_pair(status, value);
             })
        .def("adsd3500SetEnablePhaseInvalidation",
             &aditof::Camera::adsd3500SetEnablePhaseInvalidation,
             py::arg("value"))
        .def("adsd3500SetEnableTemperatureCompensation",
             &aditof::Camera::adsd3500SetEnableTemperatureCompensation,
             py::arg("value"))
        .def("adsd3500SetEnableMetadatainAB",
             &aditof::Camera::adsd3500SetEnableMetadatainAB, py::arg("value"))
        .def("adsd3500DisableCCBM", &aditof::Camera::adsd3500DisableCCBM,
             py::arg("value"))
        .def("adsd3500IsCCBMsupported",
             [](aditof::Camera &camera) {
                 bool supported;
                 aditof::Status status =
                     camera.adsd3500IsCCBMsupported(supported);
                 return std::make_pair(status, supported);
             })
        .def("adsd3500ResetIniParamsForMode",
             &aditof::Camera::adsd3500ResetIniParamsForMode, py::arg("value"))
        .def("adsd3500GetEnableMetadatainAB",
             [](aditof::Camera &camera) {
                 uint16_t value;
                 aditof::Status status =
                     camera.adsd3500GetEnableMetadatainAB(value);
                 return std::make_pair(status, value);
             })
        .def("adsd3500SetGenericTemplate",
             &aditof::Camera::adsd3500SetGenericTemplate, py::arg("reg"),
             py::arg("value"))
        .def("adsd3500GetGenericTemplate",
             [](aditof::Camera &camera, uint16_t reg) {
                 uint16_t value;
                 aditof::Status status =
                     camera.adsd3500GetGenericTemplate(reg, value);
                 return std::make_pair(status, value);
             })
        .def(
            "adsd3500GetStatus",
            [](aditof::Camera &camera, int chipStatus, int imagerStatus) {
                aditof::Status status =
                    camera.adsd3500GetStatus(chipStatus, imagerStatus);
                return std::make_tuple(status, chipStatus, imagerStatus);
            },
            py::arg("chipStatus"), py::arg("imagerStatus"))
        .def(
            "readRGBDCalibrationFromChip",
            [](aditof::Camera &camera) {
                uint8_t data[160] = {};
                aditof::Status status =
                    camera.readRGBDCalibrationFromChip(data);
                return std::make_tuple(
                    status, py::bytes(reinterpret_cast<const char *>(data),
                                      sizeof(data)));
            },
            "Read the 160-byte RGBD calibration (command 0x30). Call after "
            "setMode() and before start(). Returns (status, bytes).")
        .def(
            "getRGBDCalibration",
            [](aditof::Camera &camera) {
                aditof::RGBDCalibration calib;
                aditof::Status status = camera.getRGBDCalibration(calib);
                const aditof::CameraIntrinsicsCalib &k = calib.rgb;
                aditof::IntrinsicParameters rgb;
                rgb.fx = k.fx;
                rgb.fy = k.fy;
                rgb.cx = k.cx;
                rgb.cy = k.cy;
                rgb.codx = k.codx;
                rgb.cody = k.cody;
                rgb.k1 = k.k1;
                rgb.k2 = k.k2;
                rgb.k3 = k.k3;
                rgb.k4 = k.k4;
                rgb.k5 = k.k5;
                rgb.k6 = k.k6;
                rgb.p2 = k.p2;
                rgb.p1 = k.p1;
                py::array_t<float> rotation({3, 3});
                std::copy(calib.extrinsics.R, calib.extrinsics.R + 9,
                          rotation.mutable_data());
                py::array_t<float> translation(3);
                std::copy(calib.extrinsics.t, calib.extrinsics.t + 3,
                          translation.mutable_data());
                return std::make_tuple(status, rgb, rotation, translation);
            },
            "RGB intrinsics and ToF-to-RGB extrinsics (command 0x30). Call "
            "after setMode() and before start(). Returns (status, "
            "rgbIntrinsics, R, t): IntrinsicParameters, 3x3 rotation and "
            "translation in mm, with P_rgb = R @ P_tof + t.")
        .def("adsd3500setEnableDynamicModeSwitching",
             &aditof::Camera::adsd3500setEnableDynamicModeSwitching,
             py::arg("enable"))
        .def("adsds3500setDynamicModeSwitchingSequence",
             &aditof::Camera::adsds3500setDynamicModeSwitchingSequence,
             py::arg("sequence"))
        .def("setModeFusion", &aditof::Camera::setModeFusion, py::arg("config"))
        .def("getModeFusion",
             [](aditof::Camera &camera) {
                 aditof::ModeFusionConfig config;
                 aditof::Status status = camera.getModeFusion(config);
                 return std::make_pair(status, config);
             })
        .def(
            "getModeFusionPartners",
            [](aditof::Camera &camera, aditof::ModeFusionMethod method,
               uint8_t mode) {
                std::set<std::pair<uint8_t, std::string>> partners;
                aditof::Status status =
                    camera.getModeFusionPartners(method, mode, partners);
                return std::make_pair(status, partners);
            },
            py::arg("method"), py::arg("mode"))
        .def("getSupportedDepthAlgorithms",
             [](aditof::Camera &camera) {
                 std::vector<aditof::DepthAlgorithm> algorithms;
                 aditof::Status status =
                     camera.getSupportedDepthAlgorithms(algorithms);
                 return std::make_pair(status, algorithms);
             })
        .def("setLensScatterCompensation",
             &aditof::Camera::setLensScatterCompensation, py::arg("enable"))
        .def("setLensScatterBackend", &aditof::Camera::setLensScatterBackend,
             py::arg("backend"))
        .def("getLensScatterBackends",
             [](aditof::Camera &camera) {
                 std::vector<aditof::LensScatterBackend> backends;
                 aditof::Status status =
                     camera.getLensScatterBackends(backends);
                 return std::make_pair(status, backends);
             })
        .def("getLensScatterBackend",
             [](aditof::Camera &camera) {
                 aditof::LensScatterBackend backend;
                 aditof::Status status = camera.getLensScatterBackend(backend);
                 return std::make_pair(status, backend);
             })
        .def(
            "readSerialNumber",
            [](aditof::Camera &camera, std::string serialNumber,
               bool useCacheValue) {
                aditof::Status status =
                    camera.readSerialNumber(serialNumber, useCacheValue);
                return std::make_pair(status, serialNumber);
            },
            py::arg("serialNumber"), py::arg("useCacheValue"))
        .def("getImagerType",
             [](aditof::Camera &camera) {
                 aditof::ImagerType imagerType;
                 aditof::Status status = camera.getImagerType(imagerType);
                 return std::make_pair(status, imagerType);
             })
        .def(
            "getDepthParamtersMap",
            [](aditof::Camera &camera, uint16_t mode) {
                std::map<std::string, std::string> params;
                aditof::Status status =
                    camera.getDepthParamtersMap(mode, params);
                py::dict pyParams;
                for (const auto &pair : params) {
                    pyParams[py::str(pair.first)] = py::str(pair.second);
                }
                return std::make_pair(status, pyParams);
            },
            py::arg("mode"))
        .def(
            "getDepthAlgorithmParams",
            [](aditof::Camera &camera, aditof::DepthAlgorithm algorithm,
               uint16_t mode) {
                std::map<std::string, std::string> params;
                aditof::Status status =
                    camera.getDepthAlgorithmParams(algorithm, mode, params);
                py::dict pyParams;
                for (const auto &pair : params) {
                    pyParams[py::str(pair.first)] = py::str(pair.second);
                }
                return std::make_pair(status, pyParams);
            },
            py::arg("algorithm"), py::arg("mode"))
        .def("resetDepthProcessParams",
             &aditof::Camera::resetDepthProcessParams)
        .def("setRotationEnabled", &aditof::Camera::setRotationEnabled,
             py::arg("enable"))
        .def("setRgbRotate180", &aditof::Camera::setRgbRotate180,
             py::arg("enable"),
             "Rotate the RGB image 180 degrees; applied at the next "
             "setMode().");

    // Frame
    py::class_<aditof::Frame>(m, "Frame")
        .def(py::init<>())
        .def("setDetails", &aditof::Frame::setDetails, py::arg("details"),
             py::arg("bitsInConf"), py::arg("bitsInAB"))
        .def("getDetails", &aditof::Frame::getDetails, py::arg("details"))
        .def("getDataDetails", &aditof::Frame::getDataDetails,
             py::arg("dataType"), py::arg("dataDetails"))
        .def(
            "getData",
            [](aditof::Frame &frame, const std::string &dataType) -> frameData {
                frameData f;

                frame.getData(dataType,
                              reinterpret_cast<uint16_t **>(&f.pData));
                frame.getDataDetails(dataType, f.details);

                return f;
            },
            py::arg("dataType"))
        .def("getMetadataStruct",
             [](aditof::Frame &frame) {
                 aditof::Metadata metadata;
                 aditof::Status status = frame.getMetadataStruct(metadata);
                 return std::make_pair(status, metadata);
             })
        .def("haveDataType", &aditof::Frame::haveDataType, py::arg("dataType"));

    // DepthSensorInterface
    py::class_<aditof::DepthSensorInterface,
               std::shared_ptr<aditof::DepthSensorInterface>>(
        m, "DepthSensorInterface")
        .def("open", &aditof::DepthSensorInterface::open)
        .def("start", &aditof::DepthSensorInterface::start)
        .def("stop", &aditof::DepthSensorInterface::stop)
        .def(
            "getAvailableModes",
            [](aditof::DepthSensorInterface &device, py::list modes) {
                std::vector<std::uint8_t> modeList;
                aditof::Status status = device.getAvailableModes(modeList);

                for (const auto &mode : modeList)
                    modes.append(mode);

                return status;
            },
            py::arg("modes"))
        .def("getModeDetails", &aditof::DepthSensorInterface::getModeDetails,
             py::arg("mode"), py::arg("details"))
        .def(
            "setMode",
            [](aditof::DepthSensorInterface &device,
               const aditof::DepthSensorModeDetails &mode) {
                return device.setMode(mode);
            },
            py::arg("mode"))
        .def(
            "setMode",
            [](aditof::DepthSensorInterface &device, const uint8_t &mode) {
                return device.setMode(mode);
            },
            py::arg("mode"))
        .def(
            "getFrame",
            [](aditof::DepthSensorInterface &device,
               py::array_t<uint16_t> buffer) {
                py::buffer_info buffInfo = buffer.request(true);
                uint16_t *ptr = static_cast<uint16_t *>(buffInfo.ptr);

                return device.getFrame(ptr);
            },
            py::arg("buffer"))
        .def(
            "getAvailableControls",
            [](const aditof::DepthSensorInterface &device, py::list controls) {
                std::vector<std::string> controlsList;
                aditof::Status status =
                    device.getAvailableControls(controlsList);

                for (const auto &control : controlsList)
                    controls.append(control);

                return status;
            },
            py::arg("controls"))
        .def(
            "adsd3500_read_cmd",
            [](aditof::DepthSensorInterface &device, uint16_t cmd,
               py::array_t<uint16_t> data, unsigned int usDelay) {
                auto hw =
                    dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                if (!hw)
                    return std::make_pair(aditof::Status::UNAVAILABLE,
                                          (uint16_t *)nullptr);
                py::buffer_info dataBuffInfo = data.request();
                uint16_t *dataPtr = static_cast<uint16_t *>(dataBuffInfo.ptr);
                aditof::Status status =
                    hw->adsd3500_read_cmd(cmd, dataPtr, usDelay);
                return std::make_pair(status, dataPtr);
            },
            py::arg("cmd"), py::arg("data"), py::arg("usDelay"))
        .def(
            "adsd3500_write_cmd",
            [](aditof::DepthSensorInterface &device, uint16_t cmd,
               uint16_t data) {
                auto hw =
                    dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                if (!hw)
                    return aditof::Status::UNAVAILABLE;
                return hw->adsd3500_write_cmd(cmd, data);
            },
            py::arg("cmd"), py::arg("data"))
        .def(
            "adsd3500_read_payload_cmd",
            [](aditof::DepthSensorInterface &device, uint32_t cmd,
               py::array_t<uint8_t> readback_data, uint16_t payload_len) {
                auto hw =
                    dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                if (!hw)
                    return std::make_pair(aditof::Status::UNAVAILABLE,
                                          (uint8_t *)nullptr);
                py::buffer_info readbackBuffInfo = readback_data.request();
                uint8_t *readback_dataPtr =
                    static_cast<uint8_t *>(readbackBuffInfo.ptr);
                aditof::Status status = hw->adsd3500_read_payload_cmd(
                    cmd, readback_dataPtr, payload_len);
                return std::make_pair(status, readback_dataPtr);
            },
            py::arg("cmd"), py::arg("readback_data"), py::arg("payload_len"))
        .def(
            "adsd3500_read_payload",
            [](aditof::DepthSensorInterface &device,
               py::array_t<uint8_t> payload, uint16_t payload_len) {
                auto hw =
                    dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                if (!hw)
                    return std::make_pair(aditof::Status::UNAVAILABLE,
                                          (uint8_t *)nullptr);
                py::buffer_info payloadBuffInfo = payload.request();
                uint8_t *payloadPtr =
                    static_cast<uint8_t *>(payloadBuffInfo.ptr);
                aditof::Status status =
                    hw->adsd3500_read_payload(payloadPtr, payload_len);
                return std::make_pair(status, payloadPtr);
            },
            py::arg("payload"), py::arg("payload_len"))
        .def(
            "adsd3500_write_payload_cmd",
            [](aditof::DepthSensorInterface &device,
               py::array_t<uint8_t> payload, uint32_t cmd,
               uint16_t payload_len) {
                auto hw =
                    dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                if (!hw)
                    return aditof::Status::UNAVAILABLE;
                py::buffer_info payloadBuffInfo = payload.request();
                uint8_t *payloadPtr =
                    static_cast<uint8_t *>(payloadBuffInfo.ptr);
                return hw->adsd3500_write_payload_cmd(cmd, payloadPtr,
                                                      payload_len);
            },
            py::arg("cmd"), py::arg("payload"), py::arg("payload_len"))
        .def(
            "adsd3500_write_payload",
            [](aditof::DepthSensorInterface &device,
               py::array_t<uint8_t> payload, uint16_t payload_len) {
                auto hw =
                    dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                if (!hw)
                    return aditof::Status::UNAVAILABLE;
                py::buffer_info payloadBuffInfo = payload.request();
                uint8_t *payloadPtr =
                    static_cast<uint8_t *>(payloadBuffInfo.ptr);
                return hw->adsd3500_write_payload(payloadPtr, payload_len);
            },
            py::arg("payload"), py::arg("payload_len"))
        .def("adsd3500_reset",
             [](aditof::DepthSensorInterface &device) {
                 auto hw =
                     dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                 if (!hw)
                     return aditof::Status::UNAVAILABLE;
                 return hw->adsd3500_reset();
             })
        .def(
            "adsd3500_register_interrupt_callback",
            [](aditof::DepthSensorInterface &device,
               aditof::SensorInterruptCallback &cb) {
                auto hw =
                    dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                if (!hw)
                    return aditof::Status::UNAVAILABLE;
                return hw->adsd3500_register_interrupt_callback(cb);
            },
            py::arg("cb"))
        .def(
            "adsd3500_unregister_interrupt_callback",
            [](aditof::DepthSensorInterface &device,
               aditof::SensorInterruptCallback &cb) {
                auto hw =
                    dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                if (!hw)
                    return aditof::Status::UNAVAILABLE;
                return hw->adsd3500_unregister_interrupt_callback(cb);
            },
            py::arg("cb"))
        .def("setControl", &aditof::DepthSensorInterface::setControl,
             py::arg("control"), py::arg("value"))
        .def("getControl", &aditof::DepthSensorInterface::getControl,
             py::arg("control"), py::arg("value"))
        .def("getDetails", &aditof::DepthSensorInterface::getDetails,
             py::arg("details"))
        .def(
            "getHandle",
            [](aditof::DepthSensorInterface &device, void *handle) {
                aditof::Status status =
                    device.getHandle(static_cast<void **>(handle));
                return std::make_pair(status, handle);
            },
            py::arg("handle"))
        .def("getName", &aditof::DepthSensorInterface::getName, py::arg("name"))
        .def(
            "initTargetDepthCompute",
            [](aditof::DepthSensorInterface &device,
               py::array_t<uint8_t> iniFile, uint16_t iniFileLength,
               py::array_t<uint8_t> calData, uint16_t calDataLength) {
                py::buffer_info iniFileBuffInfo = iniFile.request();
                uint8_t *iniFilePtr =
                    static_cast<uint8_t *>(iniFileBuffInfo.ptr);
                py::buffer_info calDataBuffInfo = calData.request();
                uint8_t *calDataPtr =
                    static_cast<uint8_t *>(calDataBuffInfo.ptr);
                aditof::Status status = device.initTargetDepthCompute(
                    iniFilePtr, iniFileLength, calDataPtr, calDataLength);
                return std::make_tuple(status, iniFilePtr, calDataPtr);
            },
            py::arg("iniFile"), py::arg("iniFileLength"), py::arg("calData"),
            py::arg("calDataLength"))
        .def("adsd3500_getInterruptandReset",
             [](aditof::DepthSensorInterface &device) {
                 auto hw =
                     dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                 if (!hw)
                     return aditof::Status::UNAVAILABLE;
                 return hw->adsd3500_getInterruptandReset();
             })
        .def("adsd3500_get_status",
             [](aditof::DepthSensorInterface &device) {
                 auto hw =
                     dynamic_cast<aditof::Adsd3500HardwareInterface *>(&device);
                 if (!hw)
                     return std::make_tuple(aditof::Status::UNAVAILABLE, 0, 0);
                 int chipStatus, imagerStatus;
                 aditof::Status status =
                     hw->adsd3500_get_status(chipStatus, imagerStatus);
                 return std::make_tuple(status, chipStatus, imagerStatus);
             })
        .def("getDepthComputeParams",
             [](aditof::DepthSensorInterface &device) {
                 std::map<std::string, std::string> params;
                 aditof::Status status = device.getDepthComputeParams(params);
                 py::dict pyParams;
                 for (const auto &pair : params) {
                     pyParams[py::str(pair.first)] = py::str(pair.second);
                 }
                 return std::make_pair(status, pyParams);
             })
        .def(
            "setDepthComputeParams",
            [](aditof::DepthSensorInterface &device, py::dict params) {
                std::map<std::string, std::string> cppParams;
                for (std::pair<py::handle, py::handle> item : params) {
                    auto key = item.first.cast<std::string>();
                    auto value = item.second.cast<std::string>();
                    cppParams[key] = value;
                }
                return device.setDepthComputeParams(cppParams);
            },
            py::arg("params"))
        .def(
            "getIniParamsArrayForMode",
            [](aditof::DepthSensorInterface &device, int mode) {
                std::string iniStr;
                aditof::Status status =
                    device.getIniParamsArrayForMode(mode, iniStr);
                return std::make_pair(status, iniStr);
            },
            py::arg("mode"))
        .def(
            "startRecording",
            [](aditof::DepthSensorInterface &device, std::string &fileName,
               py::array_t<uint8_t> parameters) {
                auto rec = dynamic_cast<aditof::RecordableInterface *>(&device);
                if (!rec)
                    return aditof::Status::UNAVAILABLE;
                py::buffer_info paramBuffInfo = parameters.request();
                uint8_t *paramPtr = static_cast<uint8_t *>(paramBuffInfo.ptr);
                return rec->startRecording(fileName, paramPtr,
                                           paramBuffInfo.size);
            },
            py::arg("fileName"), py::arg("parameters"))
        .def("stopRecording",
             [](aditof::DepthSensorInterface &device) {
                 auto rec =
                     dynamic_cast<aditof::RecordableInterface *>(&device);
                 if (!rec)
                     return aditof::Status::UNAVAILABLE;
                 return rec->stopRecording();
             })
        .def(
            "setPlaybackFile",
            [](aditof::DepthSensorInterface &device, std::string &filePath) {
                auto play = dynamic_cast<aditof::PlaybackInterface *>(&device);
                if (!play)
                    return aditof::Status::UNAVAILABLE;
                return play->setPlaybackFile(filePath);
            },
            py::arg("filePath"))
        .def("stopPlayback",
             [](aditof::DepthSensorInterface &device) {
                 auto play = dynamic_cast<aditof::PlaybackInterface *>(&device);
                 if (!play)
                     return aditof::Status::UNAVAILABLE;
                 return play->stopPlayback();
             })
        .def(
            "getHeader",
            [](aditof::DepthSensorInterface &device,
               py::array_t<uint8_t> buffer) {
                auto play = dynamic_cast<aditof::PlaybackInterface *>(&device);
                if (!play)
                    return aditof::Status::UNAVAILABLE;
                py::buffer_info buffInfo = buffer.request();
                uint8_t *ptr = static_cast<uint8_t *>(buffInfo.ptr);
                return play->getHeader(ptr, buffInfo.size);
            },
            py::arg("buffer"))
        .def("getFrameCount", [](aditof::DepthSensorInterface &device) {
            auto play = dynamic_cast<aditof::PlaybackInterface *>(&device);
            if (!play)
                return std::make_pair(aditof::Status::UNAVAILABLE, (uint32_t)0);
            uint32_t frameCount;
            aditof::Status status = play->getFrameCount(frameCount);
            return std::make_pair(status, frameCount);
        });

    // FrameHandler
    // FrameHandler
    // Note: saveFrameToFile and saveFrameToFileMultithread removed (deprecated).
    // Python users should use Camera.startRecording() and stopRecording() instead.
    py::class_<aditof::FrameHandler>(m, "FrameHandler")
        .def(py::init<>())
        .def("setOutputFilePath", &aditof::FrameHandler::setOutputFilePath,
             py::arg("filePath"))
        .def("setInputFileName", &aditof::FrameHandler::setInputFileName,
             py::arg("fullFileName"))
        .def("readNextFrame", &aditof::FrameHandler::readNextFrame,
             py::arg("frame"), py::arg("fullFileName"),
             py::return_value_policy::reference_internal)
        .def("setCustomFormat", &aditof::FrameHandler::setCustomFormat,
             py::arg("format"))
        .def("storeFramesToSingleFile",
             &aditof::FrameHandler::storeFramesToSingleFile, py::arg("enable"))
        .def("setFrameContent", &aditof::FrameHandler::setFrameContent,
             py::arg("frameContent"))
        .def(
            "SnapShotFrames",
            [](aditof::FrameHandler &handler, const char *baseFileName,
               aditof::Frame &frame, py::object ab, py::object depth) {
                uint8_t *abPtr = nullptr;
                uint8_t *depthPtr = nullptr;

                if (!ab.is_none()) {
                    auto abArray = ab.cast<py::array_t<uint8_t>>();
                    py::buffer_info abBuffInfo = abArray.request();
                    abPtr = static_cast<uint8_t *>(abBuffInfo.ptr);
                }

                if (!depth.is_none()) {
                    auto depthArray = depth.cast<py::array_t<uint8_t>>();
                    py::buffer_info depthBuffInfo = depthArray.request();
                    depthPtr = static_cast<uint8_t *>(depthBuffInfo.ptr);
                }

                aditof::Status status = handler.SnapShotFrames(
                    baseFileName, &frame, abPtr, depthPtr);
                return status;
            },
            py::arg("baseFileName"), py::arg("frame"),
            py::arg("ab").none(true) = py::none(),
            py::arg("depth").none(true) = py::none());

    // RGBDCoregistration
    py::class_<aditof::RGBDCoregistration>(m, "RGBDCoregistration")
        .def(py::init<>())
        .def(
            "loadCalibrationFrom160Bytes",
            [](aditof::RGBDCoregistration &coreg, py::bytes data) {
                std::string buf = data;
                return coreg.loadCalibrationFrom160Bytes(
                    reinterpret_cast<const uint8_t *>(buf.data()), buf.size());
            },
            py::arg("data"),
            "Load calibration from the 160-byte 0x30 chip response, e.g. from "
            "Camera.readRGBDCalibrationFromChip().")
        .def(
            "colorizePointCloud",
            [](aditof::RGBDCoregistration &coreg,
               py::array_t<int16_t, py::array::c_style | py::array::forcecast>
                   xyz_in,
               py::array_t<uint8_t, py::array::c_style | py::array::forcecast>
                   bgr_in) {
                py::buffer_info xyz = xyz_in.request();
                py::buffer_info bgr = bgr_in.request();
                if (xyz.ndim < 2 || xyz.shape[xyz.ndim - 1] != 3) {
                    throw std::invalid_argument(
                        "xyz must end in a dimension of 3 (X, Y, Z)");
                }
                if (bgr.ndim != 3 || bgr.shape[2] != 3) {
                    throw std::invalid_argument("bgr must be H x W x 3");
                }

                std::vector<py::ssize_t> shape(xyz.shape.begin(),
                                               xyz.shape.end());
                shape.back() = 4;
                py::array_t<uint8_t> rgba(shape);

                const uint32_t rgbWidth = static_cast<uint32_t>(bgr.shape[1]);
                aditof::Status status = coreg.colorizePointCloud(
                    static_cast<const int16_t *>(xyz.ptr),
                    static_cast<std::size_t>(xyz.size / 3),
                    static_cast<const uint8_t *>(bgr.ptr), rgbWidth,
                    static_cast<uint32_t>(bgr.shape[0]), rgbWidth * 3u,
                    rgba.mutable_data());
                if (status != aditof::Status::OK) {
                    throw std::runtime_error("colorizePointCloud failed; is "
                                             "the calibration loaded?");
                }
                return rgba;
            },
            py::arg("xyz"), py::arg("bgr"),
            "Colour int16 xyz points (... x 3, mm) from a BGR image (H x W x "
            "3). Returns ... x 4 uint8: R, G, B and a status in A (255 = "
            "valid). Frames from a camera already carry this as xyz_color.")
        .def(
            "colorizeVisiblePoints",
            [](aditof::RGBDCoregistration &coreg,
               py::array_t<int16_t, py::array::c_style | py::array::forcecast>
                   xyz_in,
               py::array_t<uint8_t, py::array::c_style | py::array::forcecast>
                   bgr_in) {
                py::buffer_info xyz = xyz_in.request();
                py::buffer_info bgr = bgr_in.request();
                if (xyz.ndim != 3 || xyz.shape[2] != 3) {
                    throw std::invalid_argument(
                        "xyz must be H x W x 3 (X, Y, Z)");
                }
                if (bgr.ndim != 3 || bgr.shape[2] != 3) {
                    throw std::invalid_argument("bgr must be H x W x 3");
                }

                py::array_t<uint8_t> rgba(
                    {xyz.shape[0], xyz.shape[1], static_cast<py::ssize_t>(4)});

                const uint32_t rgbWidth = static_cast<uint32_t>(bgr.shape[1]);
                aditof::Status status = coreg.colorizeVisiblePoints(
                    static_cast<const int16_t *>(xyz.ptr),
                    static_cast<uint32_t>(xyz.shape[1]),
                    static_cast<uint32_t>(xyz.shape[0]),
                    static_cast<const uint8_t *>(bgr.ptr), rgbWidth,
                    static_cast<uint32_t>(bgr.shape[0]), rgbWidth * 3u,
                    rgba.mutable_data());
                if (status != aditof::Status::OK) {
                    throw std::runtime_error("colorizeVisiblePoints failed; is "
                                             "the calibration loaded?");
                }
                return rgba;
            },
            py::arg("xyz"), py::arg("bgr"),
            "colorizePointCloud() for an H x W x 3 xyz image that also marks "
            "the points a nearer point hides from the RGB camera "
            "(XYZColorStatus.Occluded, R, G, B 0). Returns H x W x 4 uint8.")
        .def("isCalibrationLoaded",
             &aditof::RGBDCoregistration::isCalibrationLoaded);

    //SDK version
    m.def("getKitVersion", &aditof::getKitVersion);
    m.def("getApiVersion", &aditof::getApiVersion);
    m.def("getBranchVersion", &aditof::getBranchVersion);
    m.def("getCommitVersion", &aditof::getCommitVersion);
}
