// SPDX-FileCopyrightText: NVIDIA CORPORATION & AFFILIATES
// Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// SPDX-License-Identifier: Apache-2.0

#include "isaac_ros_h264_decoder/decoder_node.hpp"

#include <memory>
#include <string>
#include <utility>

#include "cuda_buffer/cuda_buffer_api.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace nvidia
{
namespace isaac_ros
{
namespace h264_decoder
{

DecoderNode::DecoderNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("h264_decoder", options),
  max_bitstream_size_(declare_parameter<int32_t>("max_bitstream_size", 2097152)),
  low_latency_(declare_parameter<bool>("low_latency", false)),
  output_width_(declare_parameter<int32_t>("output_width", 1920)),
  output_height_(declare_parameter<int32_t>("output_height", 1200)),
  output_encoding_(declare_parameter<std::string>("output_encoding", "rgb8"))
{
  RCLCPP_INFO(get_logger(), "[DecoderNode] Initializing H264 Decoder Node");

  if (output_encoding_ != "rgb8" && output_encoding_ != "bgr8" &&
    output_encoding_ != "nv12" && output_encoding_ != "mono8")
  {
    RCLCPP_WARN(get_logger(),
      "[DecoderNode] Unsupported output_encoding '%s'; supported values are "
      "'rgb8', 'bgr8', 'nv12', 'mono8'. Falling back to 'rgb8'.",
      output_encoding_.c_str());
    output_encoding_ = "rgb8";
  }
  RCLCPP_INFO(get_logger(), "[DecoderNode] Output encoding: %s", output_encoding_.c_str());

  cudaError_t cuda_err = cudaStreamCreateWithFlags(&cuda_stream_, cudaStreamNonBlocking);
  if (cuda_err != cudaSuccess) {
    RCLCPP_ERROR(
      get_logger(), "[DecoderNode] Failed to create CUDA stream: %s",
      cudaGetErrorString(cuda_err));
    return;
  }

  cuda_err = format_converter_.init(cuda_stream_);
  if (cuda_err != cudaSuccess) {
    RCLCPP_ERROR(
      get_logger(), "[DecoderNode] Failed to set up NPP stream context: %s",
      cudaGetErrorString(cuda_err));
    return;
  }

  DecoderConfig dec_config;
  dec_config.max_bitstream_size = max_bitstream_size_;
  dec_config.low_latency = low_latency_;

  decoder_ = std::make_unique<V4L2Decoder>();
  decoder_->set_output_callback(
    [this](DecodedFrame && frame) {
      on_decoded_frame(std::move(frame));
    });

  if (!decoder_->initialize(dec_config)) {
    RCLCPP_ERROR(get_logger(), "[DecoderNode] Failed to initialize V4L2 decoder");
    return;
  }

  // Enable intra-process communication for zero-copy when nodes are in same process
  rclcpp::PublisherOptions pub_options;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;

  rclcpp::SubscriptionOptions sub_options;
  sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  // Accept GPU-backed compressed buffers; from_input_buffer promotes CPU buffers as needed.
  sub_options.acceptable_buffer_backends = "any";

  image_pub_ = create_publisher<sensor_msgs::msg::Image>(
    "image_uncompressed", rclcpp::QoS(1), pub_options);

  compressed_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
    "image_compressed", rclcpp::QoS(1),
    [this](const sensor_msgs::msg::CompressedImage::ConstSharedPtr & msg) {
      compressed_callback(msg);
    },
    sub_options);

  RCLCPP_INFO(get_logger(), "[DecoderNode] H264 Decoder Node initialized");
}

DecoderNode::~DecoderNode()
{
  if (decoder_) {
    decoder_->shutdown();
  }

  if (rgb_staging_ptr_) {
    cudaFree(rgb_staging_ptr_);
  }

  if (cuda_stream_) {
    cudaStreamDestroy(cuda_stream_);
    cuda_stream_ = nullptr;
  }
}

void DecoderNode::compressed_callback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & msg)
{
  size_t size = msg->data.size();
  auto read_handle = cuda_buffer_backend::from_input_buffer(msg->data, cuda_stream_);
  const uint8_t * data_ptr = read_handle.get_ptr();

  if (!data_ptr) {
    RCLCPP_ERROR(get_logger(), "[DecoderNode] Input compressed image pointer is null");
    return;
  }

  uint64_t timestamp_ns = static_cast<uint64_t>(msg->header.stamp.sec) * 1000000000ULL +
    msg->header.stamp.nanosec;

  if (!decoder_->decode_frame(data_ptr, size, timestamp_ns, msg->header.frame_id, cuda_stream_)) {
    RCLCPP_ERROR(get_logger(), "[DecoderNode] Failed to decode frame");
  }
}

void DecoderNode::on_decoded_frame(DecodedFrame && frame)
{
  uint32_t width = frame.width;
  uint32_t height = frame.height;
  const bool packed = output_encoding_ == "rgb8" || output_encoding_ == "bgr8";

  // Published in a CPU buffer, which every RMW can serialize.
  auto output = std::make_unique<sensor_msgs::msg::Image>();
  output->width = width;
  output->height = height;
  output->encoding = output_encoding_;
  output->step = packed ? width * 3 : width;
  const size_t rows = output_encoding_ == "nv12" ? height * 3 / 2 : height;
  output->data.resize(static_cast<size_t>(output->step) * rows);
  uint8_t * dst = output->data.data();
  const uint32_t out_step = output->step;

  // On cuvid (dGPU), Y and UV live in one contiguous buffer, so the UV plane
  // pointer is device_ptr + uv_offset. On Tegra (NvBufSurfaceMap + cudaHostRegister),
  // the two planes come from independent mappings, so uv_device_ptr is set.
  uint8_t * uv_ptr = frame.uv_device_ptr != nullptr ?
    frame.uv_device_ptr :
    frame.device_ptr + frame.uv_offset;

  cudaError_t err = cudaSuccess;
  if (packed) {
    // Convert into a device staging buffer, then copy it out.
    const size_t rgb_size = static_cast<size_t>(out_step) * height;
    if (rgb_staging_size_ != rgb_size) {
      cudaFree(rgb_staging_ptr_);
      rgb_staging_ptr_ = nullptr;
      rgb_staging_size_ = 0;
      err = cudaMalloc(&rgb_staging_ptr_, rgb_size);
      if (err == cudaSuccess) {
        rgb_staging_size_ = rgb_size;
      }
    }
    if (err == cudaSuccess) {
      NppStatus npp_err = format_converter_.nv12_to_rgb(
        frame.device_ptr, static_cast<int>(frame.y_pitch), uv_ptr,
        static_cast<int>(frame.uv_pitch), output_encoding_ == "bgr8", rgb_staging_ptr_,
        static_cast<int>(out_step), static_cast<int>(width), static_cast<int>(height));
      if (npp_err != NPP_SUCCESS) {
        RCLCPP_ERROR(get_logger(), "[DecoderNode] NPP NV12->RGB conversion failed: %d", npp_err);
        err = cudaErrorUnknown;
      }
    }
    if (err == cudaSuccess) {
      err = cudaMemcpyAsync(dst, rgb_staging_ptr_, rgb_size, cudaMemcpyDeviceToHost, cuda_stream_);
    }
  } else {
    // nv12/mono8: copy the decoded planes directly. The Y (luma) plane alone is a
    // valid grayscale image; nv12 additionally copies the interleaved UV plane.
    err = cudaMemcpy2DAsync(
      dst, out_step, frame.device_ptr, frame.y_pitch,
      width, height, cudaMemcpyDeviceToHost, cuda_stream_);
    if (err == cudaSuccess && output_encoding_ == "nv12") {
      // UV plane: width bytes per row (w/2 samples x 2), h/2 rows, after the Y plane.
      err = cudaMemcpy2DAsync(
        dst + static_cast<size_t>(out_step) * height, out_step, uv_ptr, frame.uv_pitch,
        width, height / 2, cudaMemcpyDeviceToHost, cuda_stream_);
    }
  }
  // Drain the stream before returning the capture buffer: work enqueued before a
  // failure may still be reading frame.device_ptr.
  cudaError_t sync_err = cudaStreamSynchronize(cuda_stream_);
  if (err == cudaSuccess) {
    err = sync_err;
  }
  const bool copy_ok = err == cudaSuccess;
  if (!copy_ok) {
    RCLCPP_ERROR(get_logger(), "[DecoderNode] Failed to output decoded %s frame: %s",
      output_encoding_.c_str(), cudaGetErrorString(err));
  }

  decoder_->return_buffer(frame.buffer_index);
  if (!copy_ok) {
    return;
  }

  output->header.stamp.sec = static_cast<int32_t>(frame.timestamp_ns / 1000000000ULL);
  output->header.stamp.nanosec = static_cast<uint32_t>(frame.timestamp_ns % 1000000000ULL);
  output->header.frame_id = frame.frame_id;

  auto stats = decoder_->get_frame_stats();
  if (stats.frames_dropped > last_frames_dropped_) {
    uint64_t new_drops = stats.frames_dropped - last_frames_dropped_;
    RCLCPP_ERROR(
      get_logger(),
      "[DecoderNode] FRAME DROP DETECTED: %lu new drop(s), total=%lu "
      "(in=%lu, out=%lu, pending=%lu)",
      new_drops, stats.frames_dropped,
      stats.frames_in, stats.frames_out, stats.pending);
    last_frames_dropped_ = stats.frames_dropped;
  }

  image_pub_->publish(std::move(output));
}

}  // namespace h264_decoder
}  // namespace isaac_ros
}  // namespace nvidia

RCLCPP_COMPONENTS_REGISTER_NODE(nvidia::isaac_ros::h264_decoder::DecoderNode)
