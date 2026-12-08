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
#ifndef DEPTH_COMPUTE_LIBRARY_H
#define DEPTH_COMPUTE_LIBRARY_H

#include <aditof/camera_definitions.h>
#include <aditof/status_definitions.h>
#include <vector>

namespace aditof {

/**
 * @brief Runtime choice of the depth compute library (libtofi_compute.so +
 * libtofi_config.so) per depth algorithm.
 *
 * TEMPORARY (two depth compute libraries): remove this loader, and link the
 * library again, once one library has every algorithm.
 *
 * For now lens scatter compensation has its own build of the library
 * (libtofi_ls_compute.so + libtofi_ls_config.so), found next to libaditof
 * (or in $ADITOF_TOFI_LENS_SCATTER_LIBDIR); the standard one is next to
 * libaditof (or in $ADITOF_TOFI_LIBDIR). Both are loaded side by side; each
 * compute context keeps using the library that created it. Once one library
 * has every algorithm, removing the libtofi_ls_* files makes both use it.
 */
namespace depth_compute_library {

/**
 * @brief Library used by the next InitTofiConfig*()/InitTofiCompute() calls.
 * @return Status::UNAVAILABLE if no library supporting algorithm loads
 */
Status select(DepthAlgorithm algorithm);

/**
 * @brief Whether a library supporting algorithm loads.
 */
bool supports(DepthAlgorithm algorithm);

/**
 * @brief Lens scatter backends whose library loads: NEON (standard library
 * with LensScatterNeonCreate, needs libfftw3f.so.3) and CUDA (lens scatter
 * library with InitLensScatterCuda, needs a usable GPU).
 */
std::vector<LensScatterBackend> lensScatterBackends();

/**
 * @brief Backend DepthAlgorithm::LensScatter uses; Auto prefers CUDA on
 * NVIDIA, else NEON.
 * @return Status::UNAVAILABLE if backend does not load
 */
Status setLensScatterBackend(LensScatterBackend backend);

/**
 * @brief Backend DepthAlgorithm::LensScatter resolves to (Neon or Cuda), Auto
 * when none loads.
 */
LensScatterBackend lensScatterBackend();

/**
 * @brief After a CUDA lens scatter context failed to build: with Auto selected
 * and NEON available, stops using CUDA.
 * @return true if lens scatter now resolves to NEON
 */
bool fallBackFromCuda();

/**
 * @brief Address of a symbol of the selected library, or nullptr.
 */
void *symbol(const char *name);

} // namespace depth_compute_library
} // namespace aditof

#endif // DEPTH_COMPUTE_LIBRARY_H
