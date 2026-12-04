# l4t_link_stubs.cmake: link against Jetson multimedia libraries that are not
# present at build time.
#
# On Jetson, the NVIDIA container runtime mounts the L4T multimedia libraries
# (libnvv4l2, libnvbufsurface, ...) from the host into the container. A build
# without that runtime, such as a GitLab CI job or the `docker build` of a
# deploy image, does not have them, and the link fails with
# "No rule to make target '/usr/lib/aarch64-linux-gnu/nvidia/libnvv4l2.so'".
#
# l4t_import_library() points an IMPORTED target at the real library when it
# exists. When it does not, it compiles an empty stand-in at configure time
# whose SONAME is the real library's, and points the target at that instead.
# The node then records only the SONAME in DT_NEEDED, and at runtime the loader
# finds the real library through the node's RPATH (/usr/lib/aarch64-linux-gnu/
# nvidia), exactly as for a build that had the library.
#
# The stand-in's file name deliberately differs from the SONAME, so the loader
# can never pick it up instead of the real library, even if its directory ends
# up on a search path. It is never installed.

function(l4t_import_library target path soname)
  if(EXISTS "${path}")
    set_property(TARGET ${target} PROPERTY IMPORTED_LOCATION "${path}")
    return()
  endif()

  set(stub_dir "${CMAKE_CURRENT_BINARY_DIR}/l4t_link_stubs")
  set(stub_src "${stub_dir}/${target}_linkstub.c")
  set(stub_lib "${stub_dir}/lib${target}_linkstub.so")
  file(MAKE_DIRECTORY "${stub_dir}")
  file(WRITE "${stub_src}" "/* Link-time stand-in for ${soname}; never loaded. */\n")
  execute_process(
    COMMAND ${CMAKE_C_COMPILER} -shared -fPIC "-Wl,-soname,${soname}"
      -o "${stub_lib}" "${stub_src}"
    RESULT_VARIABLE stub_result
    ERROR_VARIABLE stub_error)
  if(NOT stub_result EQUAL 0)
    message(FATAL_ERROR "Could not build a link stub for ${soname}: ${stub_error}")
  endif()

  message(WARNING
    "${path} not found; linking against a stand-in with SONAME ${soname}. "
    "The real library must be present at runtime (the NVIDIA container "
    "runtime mounts it on Jetson).")
  set_property(TARGET ${target} PROPERTY IMPORTED_LOCATION "${stub_lib}")
  # The stand-in defines no symbols, so with --as-needed (Ubuntu's default) the
  # linker would drop it, and the node would lose its DT_NEEDED entry for the
  # real library. Keep every library the consumer links.
  set_property(TARGET ${target} APPEND PROPERTY
    INTERFACE_LINK_OPTIONS "LINKER:--no-as-needed")
endfunction()
