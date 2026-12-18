# SPDX-FileCopyrightText: NVIDIA CORPORATION & AFFILIATES
# Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22.1)
project(slim_h264_decoder LANGUAGES C CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

execute_process(COMMAND uname -m COMMAND tr -d '\n' OUTPUT_VARIABLE ARCHITECTURE)
message(STATUS "Architecture: ${ARCHITECTURE}")

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(CUDAToolkit REQUIRED)
# V4L2 and NvBuf libraries for decoder
add_library(nvbuf_fdmap SHARED IMPORTED)
add_library(nvbufsurface SHARED IMPORTED)
add_library(nvv4l2 SHARED IMPORTED)

# x86_64: NVIDIA's nvv4l2 package installs these into the standard library directory.
if(${ARCHITECTURE} STREQUAL "x86_64")
  set(NV_LIB_DIR "/usr/lib/x86_64-linux-gnu")
  set_property(TARGET nvbuf_fdmap PROPERTY IMPORTED_LOCATION ${NV_LIB_DIR}/libnvbuf_fdmap.so)
  set_property(TARGET nvbufsurface PROPERTY IMPORTED_LOCATION ${NV_LIB_DIR}/libnvbufsurface.so)
  set_property(TARGET nvv4l2 PROPERTY IMPORTED_LOCATION ${NV_LIB_DIR}/libnvv4l2.so)
  # nvv4l2's NvBuf libraries have no SONAME; link by name so DT_NEEDED holds no absolute path.
  set_property(TARGET nvbuf_fdmap nvbufsurface PROPERTY IMPORTED_NO_SONAME TRUE)

  # libnvv4l2 has the SONAME libv4l2.so.0, which ldconfig resolves to Ubuntu's libv4l2.
  # A private link directory, searched first via RPATH, makes the decoder load NVIDIA's.
  set(NV_V4L2_LINK_DIR "${CMAKE_CURRENT_BINARY_DIR}/nvv4l2")
  file(MAKE_DIRECTORY ${NV_V4L2_LINK_DIR})
  file(CREATE_LINK ${NV_LIB_DIR}/libnvv4l2.so ${NV_V4L2_LINK_DIR}/libv4l2.so.0 SYMBOLIC)
  install(FILES ${NV_V4L2_LINK_DIR}/libv4l2.so.0 DESTINATION lib/${PROJECT_NAME}/nvv4l2)
  set(NV_CODEC_RPATH "\$ORIGIN/${PROJECT_NAME}/nvv4l2:${NV_LIB_DIR}")
elseif(${ARCHITECTURE} STREQUAL "aarch64")
  set(NV_CODEC_RPATH "/usr/lib/aarch64-linux-gnu/nvidia:/opt/deepstream_tegra/lib")
  set_property(TARGET nvbuf_fdmap PROPERTY IMPORTED_LOCATION /usr/lib/aarch64-linux-gnu/nvidia/libnvbuf_fdmap.so.1.0.0)
  set_property(TARGET nvbufsurface PROPERTY IMPORTED_LOCATION /usr/lib/aarch64-linux-gnu/nvidia/libnvbufsurface.so)
  set_property(TARGET nvv4l2 PROPERTY IMPORTED_LOCATION /usr/lib/aarch64-linux-gnu/nvidia/libnvv4l2.so)
  # The Tegra decode path copies capture buffers out with NvBufSurfTransform (from JetPack).
  add_library(nvbufsurftransform SHARED IMPORTED)
  set_property(TARGET nvbufsurftransform PROPERTY IMPORTED_LOCATION /usr/lib/aarch64-linux-gnu/nvidia/libnvbufsurftransform.so)
endif()

# DecoderNode (GXF-free implementation)
ament_auto_add_library(slim_h264_decoder_node SHARED
  src/decoder_node.cpp
  src/decoder_v4l2_impl.cpp
  src/decoder_v4l2_utils.cpp
)

target_include_directories(slim_h264_decoder_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../codec
  ${CMAKE_CURRENT_SOURCE_DIR}/../codec/nvbuf_utils
  ${CMAKE_CURRENT_SOURCE_DIR}/../codec/libv4l2/include
)

target_link_libraries(slim_h264_decoder_node
  CUDA::cuda_driver
  CUDA::cudart
  # Static NPP avoids a runtime dependency on the ~160 MB libnpp package.
  CUDA::nppicc_static
  CUDA::nppc_static
  CUDA::culibos
  nvv4l2
  nvbufsurface
  nvbuf_fdmap
)
if(TARGET nvbufsurftransform)
  target_link_libraries(slim_h264_decoder_node nvbufsurftransform)
endif()

rclcpp_components_register_nodes(slim_h264_decoder_node "nvidia::isaac_ros::h264_decoder::DecoderNode")
set(node_plugins "${node_plugins}nvidia::isaac_ros::h264_decoder::DecoderNode;$<TARGET_FILE:slim_h264_decoder_node>\n")
set_target_properties(slim_h264_decoder_node PROPERTIES
  BUILD_WITH_INSTALL_RPATH TRUE
  BUILD_RPATH_USE_ORIGIN TRUE
  INSTALL_RPATH_USE_LINK_PATH TRUE)

# Ensure NVIDIA multimedia libraries can be resolved in non-login runtimes.
if(${ARCHITECTURE} STREQUAL "x86_64" OR ${ARCHITECTURE} STREQUAL "aarch64")
  set_target_properties(slim_h264_decoder_node PROPERTIES INSTALL_RPATH "${NV_CODEC_RPATH}")
  target_link_options(slim_h264_decoder_node PRIVATE "-Wl,--disable-new-dtags")
endif()


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # The FindPythonInterp and FindPythonLibs modules are removed
  if(POLICY CMP0148)
    cmake_policy(SET CMP0148 OLD)
  endif()

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/slim_h264_decoder_pol.py)
endif()

ament_auto_package(INSTALL_TO_SHARE launch)
