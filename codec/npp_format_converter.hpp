// SPDX-FileCopyrightText: Copyright (c) 2026 University of Zurich, Balgrist ORX
// SPDX-License-Identifier: Apache-2.0

#ifndef CODEC__NPP_FORMAT_CONVERTER_HPP_
#define CODEC__NPP_FORMAT_CONVERTER_HPP_

#include <cuda_runtime.h>
#include <nppi_color_conversion.h>

#include <cstdint>
#include <utility>

namespace nvidia
{
namespace isaac_ros
{
namespace codec
{

// Packed 8-bit RGB/BGR <-> NV12 (BT.601 limited range) on a caller-owned CUDA stream.
class NppFormatConverter
{
public:
  // Bind to `stream`; NPP needs the device properties alongside the stream handle.
  cudaError_t init(cudaStream_t stream)
  {
    ctx_ = NppStreamContext{};
    ctx_.hStream = stream;
    cudaError_t e = cudaGetDevice(&ctx_.nCudaDeviceId);
    const int dev = ctx_.nCudaDeviceId;
    int shared_mem = 0;
    if (e == cudaSuccess) {
      e = cudaDeviceGetAttribute(&ctx_.nMultiProcessorCount, cudaDevAttrMultiProcessorCount, dev);
    }
    if (e == cudaSuccess) {
      e = cudaDeviceGetAttribute(
        &ctx_.nMaxThreadsPerMultiProcessor, cudaDevAttrMaxThreadsPerMultiProcessor, dev);
    }
    if (e == cudaSuccess) {
      e = cudaDeviceGetAttribute(&ctx_.nMaxThreadsPerBlock, cudaDevAttrMaxThreadsPerBlock, dev);
    }
    if (e == cudaSuccess) {
      e = cudaDeviceGetAttribute(&shared_mem, cudaDevAttrMaxSharedMemoryPerBlock, dev);
      ctx_.nSharedMemPerBlock = static_cast<size_t>(shared_mem);
    }
    if (e == cudaSuccess) {
      e = cudaDeviceGetAttribute(
        &ctx_.nCudaDevAttrComputeCapabilityMajor, cudaDevAttrComputeCapabilityMajor, dev);
    }
    if (e == cudaSuccess) {
      e = cudaDeviceGetAttribute(
        &ctx_.nCudaDevAttrComputeCapabilityMinor, cudaDevAttrComputeCapabilityMinor, dev);
    }
    if (e == cudaSuccess) {
      e = cudaStreamGetFlags(stream, &ctx_.nStreamFlags);
    }
    return e;
  }

  // Enqueue RGB/BGR -> NV12; `y` and `uv` are the NV12 planes, both with pitch `nv12_pitch`.
  NppStatus rgb_to_nv12(
    const uint8_t * src, int src_pitch, bool bgr,
    uint8_t * y, uint8_t * uv, int nv12_pitch, int width, int height) const
  {
    // Rows produce Y, Cb, Cr; columns weight R, G, B plus an offset. Limited range
    // (Y 16-235, CbCr 16-240) matches the encoder's VUI, which does not signal full range.
    Npp32f twist[3][4] = {
      {0.256788f, 0.504129f, 0.097906f, 16.0f},
      {-0.148223f, -0.290993f, 0.439216f, 128.0f},
      {0.439216f, -0.367788f, -0.071427f, 128.0f},
    };
    if (bgr) {
      for (auto & row : twist) {
        std::swap(row[0], row[2]);
      }
    }
    Npp8u * dst[2] = {y, uv};
    int dst_pitch[2] = {nv12_pitch, nv12_pitch};
    return nppiRGBToNV12_8u_ColorTwist32f_C3P2R_Ctx(
      src, src_pitch, dst, dst_pitch, NppiSize{width, height}, twist, ctx_);
  }

  // Enqueue NV12 -> packed RGB/BGR.
  NppStatus nv12_to_rgb(
    const uint8_t * y, int y_pitch, const uint8_t * uv, int uv_pitch, bool bgr,
    uint8_t * dst, int dst_pitch, int width, int height) const
  {
    // Inverse of the matrix above: columns weight Y, Cb, Cr. For YUV -> RGB, NPP adds the
    // fourth column to the inputs (Y, Cb, Cr) before applying the matrix.
    Npp32f twist[3][4] = {
      {1.164384f, 0.0f, 1.596027f, -16.0f},
      {1.164384f, -0.391762f, -0.812968f, -128.0f},
      {1.164384f, 2.017232f, 0.0f, -128.0f},
    };
    if (bgr) {
      // Swap the R and B output rows; the fourth column holds per-input offsets and stays.
      for (int c = 0; c < 3; ++c) {
        std::swap(twist[0][c], twist[2][c]);
      }
    }
    const Npp8u * src[2] = {y, uv};
    int src_pitch[2] = {y_pitch, uv_pitch};
    return nppiNV12ToRGB_8u_ColorTwist32f_P2C3R_Ctx(
      src, src_pitch, dst, dst_pitch, NppiSize{width, height}, twist, ctx_);
  }

private:
  NppStreamContext ctx_{};
};

}  // namespace codec
}  // namespace isaac_ros
}  // namespace nvidia

#endif  // CODEC__NPP_FORMAT_CONVERTER_HPP_
