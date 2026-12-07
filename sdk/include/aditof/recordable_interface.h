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
#ifndef RECORDABLE_INTERFACE_H
#define RECORDABLE_INTERFACE_H

#include <aditof/status_definitions.h>
#include <cstdint>
#include <string>

namespace aditof {

/// Marker of an RGB record in a recording; depth records use 0xFFFFFFFF.
/// Payload: depth frame number, depth width, depth height, RGB image width,
/// RGB image height (uint32 each), then the RGB image: B, G, R per pixel.
constexpr uint32_t RGB_RECORD_MARKER = 0x20424752;

/// Number of uint32 fields before the image in an RGB record payload.
constexpr uint32_t RGB_RECORD_HEADER_WORDS = 5;

/**
 * @class RecordableInterface
 * @brief Interface for sensors that support frame recording (ISP segregation).
 * 
 * Enables live frame capture to be written to disk for later analysis or playback.
 * Only sensors with active hardware capture implement this interface.
 * 
 * Offline/playback-only sensors should NOT implement this interface.
 */
class RecordableInterface {
  public:
    /**
     * @brief Destructor
     */
    virtual ~RecordableInterface() = default;

    /**
     * @brief Start recording frames to a file
     * @param[in] fileName - Name of the file to record to
     * @param[in] parameters - Recording parameters buffer
     * @param[in] paramSize - Size of parameters buffer in bytes
     * @return Status
     */
    virtual aditof::Status startRecording(std::string &fileName,
                                          uint8_t *parameters,
                                          uint32_t paramSize) = 0;

    /**
     * @brief Stop the current recording session
     * @return Status
     */
    virtual aditof::Status stopRecording() = 0;

    /**
     * @brief Adds the RGB image of one depth frame to the current recording
     * @param[in] frameNumber - Depth frame number the image belongs to
     * @param[in] width - Depth frame width
     * @param[in] height - Depth frame height
     * @param[in] rgbImage - RGB image, B, G, R per pixel
     * @param[in] rgbWidth - RGB image width
     * @param[in] rgbHeight - RGB image height
     * @param[in] rgbStride - Bytes per row of rgbImage
     * @return Status::UNAVAILABLE when not recording or not supported
     */
    virtual aditof::Status writeRgbRecord(uint32_t frameNumber, uint32_t width,
                                          uint32_t height,
                                          const uint8_t *rgbImage,
                                          uint32_t rgbWidth, uint32_t rgbHeight,
                                          uint32_t rgbStride) {
        return aditof::Status::UNAVAILABLE;
    }
};

} // namespace aditof

#endif // RECORDABLE_INTERFACE_H
