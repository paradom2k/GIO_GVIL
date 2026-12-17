# GIO_GVIL

cmake_minimum_required(VERSION 3.20)
# Prefer the bundled Ninja when the Ninja generator is selected and no program was found.
if(CMAKE_GENERATOR MATCHES "^Ninja")
  set(_GIO_BUNDLED_NINJA "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ninja/ninja.exe")
  if(EXISTS "${_GIO_BUNDLED_NINJA}" AND NOT EXISTS "${CMAKE_MAKE_PROGRAM}")
    set(CMAKE_MAKE_PROGRAM "${_GIO_BUNDLED_NINJA}" CACHE FILEPATH "Ninja executable" FORCE)
  endif()
  unset(_GIO_BUNDLED_NINJA)
endif()

project(gio_gvins LANGUAGES C CXX)


if(CMAKE_BINARY_DIR STREQUAL CMAKE_SOURCE_DIR)
  message(FATAL_ERROR "GIO_GVIL requires an out-of-source build: cmake -S . -B build")
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


set(GIO_ORB_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/orbslam3")
set(GIO_ORB_OVERLAY "${CMAKE_CURRENT_SOURCE_DIR}/patches/orbslam3/overlay")
set(GIO_ORB "${CMAKE_BINARY_DIR}/thirdparty/orbslam3")
set(GIO_COMPAT "${CMAKE_CURRENT_SOURCE_DIR}/src/compat/orbslam3")
set(GIO_SRC "${CMAKE_CURRENT_SOURCE_DIR}/src/gio")

file(GLOB_RECURSE GIO_ORB_OVERLAY_INPUTS "${GIO_ORB_OVERLAY}/*")
file(GLOB_RECURSE GIO_ORB_UPSTREAM_INPUTS "${GIO_ORB_SOURCE}/*")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  ${GIO_ORB_OVERLAY_INPUTS} ${GIO_ORB_UPSTREAM_INPUTS})
file(REMOVE_RECURSE "${GIO_ORB}")
file(COPY "${GIO_ORB_SOURCE}/" DESTINATION "${GIO_ORB}")
if(EXISTS "${GIO_ORB_OVERLAY}")
  # Remove overlay targets first: file(COPY) skips files whose timestamps already match.
  file(GLOB_RECURSE _GIO_ORB_OVERLAY_FILES RELATIVE "${GIO_ORB_OVERLAY}" "${GIO_ORB_OVERLAY}/*")
  foreach(_gio_rel IN LISTS _GIO_ORB_OVERLAY_FILES)
    if(NOT IS_DIRECTORY "${GIO_ORB_OVERLAY}/${_gio_rel}")
      file(REMOVE "${GIO_ORB}/${_gio_rel}")
    endif()
  endforeach()
  file(COPY "${GIO_ORB_OVERLAY}/" DESTINATION "${GIO_ORB}")
  unset(_GIO_ORB_OVERLAY_FILES)
  unset(_gio_rel)
endif()


set(GIO_THIRDPARTY "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty")
if(MSVC)
  set(GIO_OPENCV_DEFAULT "${GIO_THIRDPARTY}/opencv/msvc")
  set(GIO_GLFW_DEFAULT "${GIO_THIRDPARTY}/glfw/msvc")
elseif(MINGW)
  set(GIO_OPENCV_DEFAULT "${GIO_THIRDPARTY}/opencv/mingw")
  set(GIO_GLFW_DEFAULT "${GIO_THIRDPARTY}/glfw/mingw")
else()
  set(GIO_OPENCV_DEFAULT "${GIO_THIRDPARTY}/opencv/msvc")
  set(GIO_GLFW_DEFAULT "${GIO_THIRDPARTY}/glfw/msvc")
endif()

set(GIO_OPENCV_ROOT "${GIO_OPENCV_DEFAULT}" CACHE PATH "OpenCV installation root")
set(GIO_EIGEN_ROOT "${GIO_THIRDPARTY}/eigen/eigen3"
    CACHE PATH "Eigen include root (so that <Eigen/Core> resolves)")
set(GIO_EIGEN_PARENT "${GIO_THIRDPARTY}/eigen"
    CACHE PATH "the directory containing eigen3/ (g2o includes eigen3/Eigen/...)")
# Repository Boost-compatible headers satisfy the DBoW2 serialization includes.
set(GIO_BOOST_ROOT "${GIO_THIRDPARTY}/boost" CACHE PATH "Boost header root")
set(GIO_GLFW_ROOT "${GIO_GLFW_DEFAULT}"
    CACHE PATH "GLFW root (include/ and lib/)")
option(GIO_BUILD_UI "build gio_ui (needs GLFW)" ON)

# ---------------------------------------------------------------- OpenCV
find_path(GIO_OPENCV_INCLUDE "opencv2/core.hpp"
          HINTS "${GIO_OPENCV_ROOT}/include" "${GIO_OPENCV_ROOT}/x64/mingw/include"
          NO_DEFAULT_PATH)
if(NOT GIO_OPENCV_INCLUDE)
  message(FATAL_ERROR "OpenCV headers not found under ${GIO_OPENCV_ROOT}")
endif()
file(GLOB GIO_OPENCV_LIBS "${GIO_OPENCV_ROOT}/lib/opencv_*.lib"
                          "${GIO_OPENCV_ROOT}/x64/vc*/lib/opencv_*.lib")
if(NOT GIO_OPENCV_LIBS)
  # MinGW builds install libopencv_*.dll.a (shared) or libopencv_*.a (static).
  file(GLOB GIO_OPENCV_LIBS "${GIO_OPENCV_ROOT}/lib/libopencv_*.dll.a"
                            "${GIO_OPENCV_ROOT}/x64/mingw/lib/libopencv_*.dll.a")
  if(NOT GIO_OPENCV_LIBS)
    file(GLOB GIO_OPENCV_LIBS "${GIO_OPENCV_ROOT}/lib/libopencv_*.a"
                              "${GIO_OPENCV_ROOT}/x64/mingw/lib/libopencv_*.a")
  endif()
endif()
if(NOT GIO_OPENCV_LIBS)
  message(FATAL_ERROR "no OpenCV import libraries under ${GIO_OPENCV_ROOT}")
endif()
list(LENGTH GIO_OPENCV_LIBS GIO_OPENCV_COUNT)
message(STATUS "gio: OpenCV ${GIO_OPENCV_INCLUDE}, ${GIO_OPENCV_COUNT} import library(ies)")

# ---------------------------------------------------------------- the ORB-SLAM3 core
file(GLOB_RECURSE GIO_ORB_CORE "${GIO_ORB}/src/*.cc" "${GIO_ORB}/src/*.cpp")
# Viewer.cc and MapDrawer.cc are ORB-SLAM3's Pangolin drawing code.  This project has no Pangolin; the few
# methods the core calls are defined in src/compat/orbslam3/port/viewer_stubs.cpp instead.  Everything
# else the core needs from the viewer is reached through those stubs.
list(FILTER GIO_ORB_CORE EXCLUDE REGEX "/Viewer\\.(cc|cpp)$")
list(FILTER GIO_ORB_CORE EXCLUDE REGEX "/MapDrawer\\.(cc|cpp)$")

file(GLOB GIO_DBOW2 "${GIO_ORB}/Thirdparty/DBoW2/DBoW2/*.cpp" "${GIO_ORB}/Thirdparty/DBoW2/DUtils/*.cpp")
file(GLOB_RECURSE GIO_G2O "${GIO_ORB}/Thirdparty/g2o/g2o/*.cpp")
list(FILTER GIO_G2O EXCLUDE REGEX "_test\\.(cpp|cc)$")   # g2o keeps unit tests inside src/, each with a main()

file(GLOB_RECURSE GIO_SOPHUS "${GIO_ORB}/Thirdparty/Sophus/*.cpp")
list(FILTER GIO_SOPHUS EXCLUDE REGEX "/py/")
list(FILTER GIO_SOPHUS EXCLUDE REGEX "/(test|tests|examples)/")
list(FILTER GIO_SOPHUS EXCLUDE REGEX "test_.*\\.(cpp|cc)$")
list(FILTER GIO_SOPHUS EXCLUDE REGEX "HelloSO3\\.(cpp|cc)$")


set(GIO_SUPPORT
  "${CMAKE_CURRENT_SOURCE_DIR}/src/common/log.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/common/types.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/data/bag_reader.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/data/bag_writer.cpp"
)

add_library(gio_orbslam3 STATIC
  ${GIO_ORB_CORE}
  "${GIO_COMPAT}/port/viewer_stubs.cpp"
  ${GIO_DBOW2}
  ${GIO_G2O}
  ${GIO_SOPHUS}
  ${GIO_SUPPORT}
)

target_include_directories(gio_orbslam3 PUBLIC
  # compat first on purpose: it holds the stand-ins for <pangolin/pangolin.h>, <unistd.h> and <openssl/md5.h>.
  # Boost serialization stubs come from the vendored thirdparty/boost directory.
  "${GIO_COMPAT}"
  "${GIO_ORB}"           # the ported headers include "Thirdparty/DBoW2/..." relative to the port root
  "${GIO_ORB}/include"
  # `src/CameraModels/Pinhole.cpp` includes "Pinhole.h" -- sibling-relative -- so the model directory has to
  # be a base of its own, not merely reachable through `include/`.
  "${GIO_ORB}/include/CameraModels"
  "${GIO_ORB}/Thirdparty"
  "${GIO_ORB}/Thirdparty/Sophus"
  "${GIO_ORB}/Thirdparty/g2o"
  "${GIO_EIGEN_ROOT}"
  "${GIO_EIGEN_PARENT}"
  "${GIO_BOOST_ROOT}"
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_include_directories(gio_orbslam3 SYSTEM PUBLIC ${GIO_OPENCV_INCLUDE})
target_link_libraries(gio_orbslam3 PUBLIC ${GIO_OPENCV_LIBS})

if(MSVC)
  target_compile_options(gio_orbslam3 PUBLIC /EHsc /utf-8 /bigobj)
  # The ported tree's POSIX/GCC habits live in one force-included header.
  target_compile_options(gio_orbslam3 PRIVATE /FI "${GIO_COMPAT}/jo_compat.h")
  target_compile_definitions(gio_orbslam3 PUBLIC _CRT_SECURE_NO_WARNINGS BOOST_ALL_NO_LIB NOMINMAX)
  # g2o's sparse solver and ORB-SLAM3's ORBextractor are both template- and loop-heavy; the release
  # optimiser is what makes the front end keep up with 30 Hz, and it is also what the reference numbers
  # were measured with.
  if(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_options(gio_orbslam3 PRIVATE /O2 /Ob2)
  endif()
elseif(MINGW)
  # GCC/MinGW: the template-heavy g2o/ORB-SLAM3 translation units need big COFF objects, and the same
  # POSIX/GCC-ism compatibility header is force-included (GCC spelling of /FI).
  target_compile_options(gio_orbslam3 PUBLIC -fexceptions -Wa,-mbig-obj)
  target_compile_options(gio_orbslam3 PRIVATE -include "${GIO_COMPAT}/jo_compat.h")
  target_compile_definitions(gio_orbslam3 PUBLIC BOOST_ALL_NO_LIB NOMINMAX)
  if(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_options(gio_orbslam3 PRIVATE -O2)
  endif()
endif()

# ---------------------------------------------------------------- gio: the configuration, the sensors, the run
add_library(gio_core STATIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src/vio/vio_window.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/vio/pose_graph_4dof.cpp"
  "${GIO_SRC}/gio_conf.cpp"
  "${GIO_SRC}/gio_files.cpp"
  "${GIO_SRC}/gio_sensors.cpp"
  "${GIO_SRC}/gio_run.cpp"
  "${GIO_SRC}/gio_lidar.cpp"
  "${GIO_SRC}/gio_epipolar.cpp"
  "${GIO_SRC}/gio_gnss.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/common/geodesy.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/common/time_system.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/data/rinex_reader.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/data/rinex_nav_reader.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/gnss/dd.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/gnss/signal.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/gnss/gnss_prep.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/epipolar/epipolar_vo.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/epipolar/window_ba.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/lidar/lidar_scan.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/lidar/lidar_odometry.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/lidar/cloud_io.cpp"
)
# Local MSVC workaround: /O2 compilation of vio_window.cpp does not terminate on this machine.
# The rest of gio_core keeps the release optimiser.
option(GIO_FAST_COMPILE "Compile the three large MSVC translation units with /Od (fast build, slower run)" OFF)
if(MSVC)
  if(GIO_FAST_COMPILE)
    set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/src/vio/vio_window.cpp"
                                "${CMAKE_CURRENT_SOURCE_DIR}/src/gio/gio_gnss.cpp"
                                "${CMAKE_CURRENT_SOURCE_DIR}/src/gnss/gnss_prep.cpp"
                                PROPERTIES COMPILE_OPTIONS "/Od")
  else()
    # /O1 instead of /Od: /Od made the 4 s window lag behind the sensor stream (GVIL/GVI dropped most
    # output epochs), while /O2 never finishes compiling these three large translation units here.
    set_source_files_properties("${CMAKE_CURRENT_SOURCE_DIR}/src/vio/vio_window.cpp"
                                "${CMAKE_CURRENT_SOURCE_DIR}/src/gio/gio_gnss.cpp"
                                "${CMAKE_CURRENT_SOURCE_DIR}/src/gnss/gnss_prep.cpp"
                                PROPERTIES COMPILE_OPTIONS "/O1")
  endif()
endif()

target_include_directories(gio_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
  "${GIO_SRC}"
  "${GIO_ORB}/include"
  "${GIO_ORB}"
)
# OpenMP for the SOFT2 matcher: its per-feature NCC searches are independent and the reference
# implementation parallelises exactly these loops.  The loop is ~50 ms serial on 4Seasons and under 10 ms
# with the cores this machine has.
if(MSVC)
  # /openmp:llvm selects the LLVM OpenMP runtime, which honours OMP_WAIT_POLICY=PASSIVE and KMP_BLOCKTIME;
  # the classic vcomp runtime spins between the small, frequent parallel regions and ignores the policy.
  target_compile_options(gio_core PRIVATE /openmp:llvm)
else()
  if(MINGW)
    target_compile_options(gio_core PRIVATE -Wa,-mbig-obj)
  endif()
  find_package(OpenMP REQUIRED)
  target_link_libraries(gio_core PRIVATE OpenMP::OpenMP_CXX)
endif()
target_link_libraries(gio_core PUBLIC gio_orbslam3)

if(MINGW)
  # gio_run.cpp (part of gio_core) calls MiniDumpWriteDump from its crash handler.  MSVC gets dbghelp from
  # the source's `#pragma comment(lib, "dbghelp.lib")`; MinGW needs the explicit link on every consumer.
  target_link_libraries(gio_core PUBLIC dbghelp)
endif()

add_executable(gio_run "${GIO_SRC}/gio_main.cpp")
target_link_libraries(gio_run PRIVATE gio_core)

function(gio_link_flags target)
  if(MSVC)
    target_link_options(${target} PRIVATE "/STACK:67108864")
    # /MAP for tools/resolve_map.py: the crash handler in gio_run.cpp prints module-relative addresses from
    # CaptureStackBackTrace, and this is the only symbol table on the machine.  It is a text file next to
    # the executable; no debugger, no dbghelp, no PDB reader.
    target_link_options(${target} PRIVATE "/MAP")
  elseif(MINGW)
    target_link_options(${target} PRIVATE "-Wl,--stack,67108864")
  endif()
endfunction()
gio_link_flags(gio_run)

# ---------------------------------------------------------------- the UI
if(GIO_BUILD_UI AND EXISTS "${GIO_SRC}/gio_ui.cpp")
  find_path(GIO_GLFW_INCLUDE "GLFW/glfw3.h" HINTS "${GIO_GLFW_ROOT}/include" NO_DEFAULT_PATH)
  find_library(GIO_GLFW_LIBRARY NAMES glfw3 glfw HINTS "${GIO_GLFW_ROOT}/lib" NO_DEFAULT_PATH)
  if(GIO_GLFW_INCLUDE AND GIO_GLFW_LIBRARY)
    add_executable(gio_ui "${GIO_SRC}/gio_ui.cpp")
    target_include_directories(gio_ui PRIVATE "${GIO_GLFW_INCLUDE}")
    target_link_libraries(gio_ui PRIVATE gio_core ${GIO_GLFW_LIBRARY} opengl32)
    if(MINGW)
      # A static GLFW built with GCC asks for gdi32 (glfw3.pc Libs.private); MSVC's prebuilt import
      # library carries its dependencies differently.
      target_link_libraries(gio_ui PRIVATE gdi32)
    endif()
    gio_link_flags(gio_ui)
    if(MSVC)
      target_compile_options(gio_ui PRIVATE /EHsc /utf-8)
    endif()
    message(STATUS "gio: gio_ui enabled (GLFW ${GIO_GLFW_LIBRARY})")
  else()
    message(STATUS "gio: gio_ui SKIPPED -- GLFW not found under ${GIO_GLFW_ROOT}")
  endif()
endif()

# ---------------------------------------------------------------- synthetic checks (no dataset needed)
# Synthetic check of the tight VIO's point-line factor (two poses, projected 3-D points, one pose recovered).
add_executable(vio_edge_test "${CMAKE_CURRENT_SOURCE_DIR}/src/vio/vio_edge_test.cpp")
target_link_libraries(vio_edge_test PRIVATE gio_core)

# Synthetic tight-VIO state/covariance check (IMU preintegration + point-line visual, no dataset).
add_executable(vio_window_test "${CMAKE_CURRENT_SOURCE_DIR}/src/vio/vio_window_test.cpp")
target_link_libraries(vio_window_test PRIVATE gio_core)

# Synthetic LiDAR-window check: IMU preintegration + scan-to-map relative-pose factors, no visual edges.
add_executable(vio_lidar_test "${CMAKE_CURRENT_SOURCE_DIR}/src/vio/vio_lidar_test.cpp")
target_link_libraries(vio_lidar_test PRIVATE gio_core)

# Marginalization unit check: prior-edge manifold Jacobian and a closed-form Schur complement.
add_executable(vio_highrate_test "${CMAKE_CURRENT_SOURCE_DIR}/src/vio/vio_highrate_test.cpp")
target_link_libraries(vio_highrate_test PRIVATE gio_core)

add_executable(vio_marg_test "${CMAKE_CURRENT_SOURCE_DIR}/src/vio/vio_marg_test.cpp")
target_link_libraries(vio_marg_test PRIVATE gio_core)

# Keyframe 4-DOF pose graph: synthetic no-op/loop/absolute-aid checks, and a trajectory smoother.
add_executable(pose_graph_4dof_test "${CMAKE_CURRENT_SOURCE_DIR}/src/vio/pose_graph_4dof_test.cpp")
target_link_libraries(pose_graph_4dof_test PRIVATE gio_core)

# Observation-level GNSS DD check: RINEX + base reconstruction only, no images or window.
add_executable(gnss_prep_check "${CMAKE_CURRENT_SOURCE_DIR}/src/gnss/gnss_prep_check.cpp")
target_link_libraries(gnss_prep_check PRIVATE gio_core)

# Configuration-reuse regression: GNSS settings must not leak into the next UI-selected config.
add_executable(conf_reset_test "${CMAKE_CURRENT_SOURCE_DIR}/src/gio/conf_reset_test.cpp")
target_link_libraries(conf_reset_test PRIVATE gio_core)

# Pack two camera directories into ROS1 image bags next to them, for runs that cannot afford per-file I/O.
add_executable(pack_stereo_bag "${CMAKE_CURRENT_SOURCE_DIR}/src/gio/pack_stereo_bag_main.cpp")
target_link_libraries(pack_stereo_bag PRIVATE gio_core)

# The packer's record layout and the bag reader's expectations, checked against a real bag.
add_executable(bag_writer_test "${CMAKE_CURRENT_SOURCE_DIR}/src/data/bag_writer_test.cpp")
target_link_libraries(bag_writer_test PRIVATE gio_core)

file(MAKE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/sol")
