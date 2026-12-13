# libvins_core.so: the ported VINS-Mono behind the C API in include/vins_capi.h.
# Dependencies come from the build container (container/build_deps.sh); pass
# DEPS_DIR (target-specific) and DEPS_COMMON_DIR (/opt/deps).
cmake_minimum_required(VERSION 3.22)
project(vins_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(DEPS_DIR "" CACHE PATH "Target-specific dependency prefix (Ceres, OpenCV)")
set(DEPS_COMMON_DIR "/opt/deps" CACHE PATH "Header-only dependencies (eigen/, boost/)")

find_package(Eigen3 3.4 REQUIRED NO_MODULE PATHS "${DEPS_COMMON_DIR}/eigen" NO_DEFAULT_PATH)
find_package(Ceres 2.1 REQUIRED PATHS "${DEPS_DIR}" NO_DEFAULT_PATH)
if(ANDROID)
    set(OpenCV_DIR "${DEPS_DIR}/opencv/sdk/native/jni/abi-${ANDROID_ABI}")
else()
    set(OpenCV_DIR "${DEPS_DIR}/lib/cmake/opencv4")
endif()
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc video calib3d features2d flann imgcodecs
    NO_DEFAULT_PATH)

set(upstream "${CMAKE_CURRENT_SOURCE_DIR}/upstream")

add_library(vins_core SHARED
    src/estimator_runner.cpp
    src/log.cpp
    src/pose_graph_runner.cpp
    src/tracker_runner.cpp
    src/vins_capi.cpp

    ${upstream}/camera_model/src/camera_models/Camera.cc
    ${upstream}/camera_model/src/camera_models/CameraFactory.cc
    ${upstream}/camera_model/src/camera_models/CataCamera.cc
    ${upstream}/camera_model/src/camera_models/EquidistantCamera.cc
    ${upstream}/camera_model/src/camera_models/PinholeCamera.cc
    ${upstream}/camera_model/src/camera_models/ScaramuzzaCamera.cc
    ${upstream}/camera_model/src/gpl/EigenQuaternionParameterization.cc
    ${upstream}/camera_model/src/gpl/gpl.cc

    ${upstream}/feature_tracker/src/feature_tracker.cpp
    ${upstream}/feature_tracker/src/parameters.cpp

    ${upstream}/vins_estimator/src/estimator.cpp
    ${upstream}/vins_estimator/src/feature_manager.cpp
    ${upstream}/vins_estimator/src/parameters.cpp
    ${upstream}/vins_estimator/src/factor/marginalization_factor.cpp
    ${upstream}/vins_estimator/src/factor/pose_local_parameterization.cpp
    ${upstream}/vins_estimator/src/factor/projection_factor.cpp
    ${upstream}/vins_estimator/src/factor/projection_td_factor.cpp
    ${upstream}/vins_estimator/src/initial/initial_aligment.cpp
    ${upstream}/vins_estimator/src/initial/initial_ex_rotation.cpp
    ${upstream}/vins_estimator/src/initial/initial_sfm.cpp
    ${upstream}/vins_estimator/src/initial/solve_5pts.cpp
    ${upstream}/vins_estimator/src/utility/utility.cpp

    ${upstream}/pose_graph/src/keyframe.cpp
    ${upstream}/pose_graph/src/pose_graph.cpp
    ${upstream}/pose_graph/src/utility/utility.cpp
    ${upstream}/pose_graph/src/ThirdParty/DBoW/BowVector.cpp
    ${upstream}/pose_graph/src/ThirdParty/DBoW/FBrief.cpp
    ${upstream}/pose_graph/src/ThirdParty/DBoW/FeatureVector.cpp
    ${upstream}/pose_graph/src/ThirdParty/DBoW/QueryResults.cpp
    ${upstream}/pose_graph/src/ThirdParty/DBoW/ScoringObject.cpp
    ${upstream}/pose_graph/src/ThirdParty/DUtils/Random.cpp
    ${upstream}/pose_graph/src/ThirdParty/DUtils/Timestamp.cpp
    ${upstream}/pose_graph/src/ThirdParty/DVision/BRIEF.cpp
    ${upstream}/pose_graph/src/ThirdParty/VocabularyBinary.cpp
)

get_target_property(eigen_include Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
# Upstream includes <eigen3/Eigen/...>.
get_filename_component(eigen_parent "${eigen_include}" DIRECTORY)
target_include_directories(vins_core
    PUBLIC include
    PRIVATE
        src
        src/ros_shim
        "${eigen_parent}"
        "${DEPS_COMMON_DIR}/boost/include"
        ${upstream}/camera_model/include
)
# Each runner sees only its own module's headers; their names clash.
set_source_files_properties(src/tracker_runner.cpp ${upstream}/feature_tracker/src/feature_tracker.cpp
    ${upstream}/feature_tracker/src/parameters.cpp
    PROPERTIES INCLUDE_DIRECTORIES "${upstream}/feature_tracker/src")
file(GLOB_RECURSE estimator_sources ${upstream}/vins_estimator/src/*.cpp)
set_source_files_properties(src/estimator_runner.cpp ${estimator_sources}
    PROPERTIES INCLUDE_DIRECTORIES "${upstream}/vins_estimator/src")
file(GLOB_RECURSE pose_graph_sources ${upstream}/pose_graph/src/*.cpp)
set_source_files_properties(src/pose_graph_runner.cpp ${pose_graph_sources}
    PROPERTIES INCLUDE_DIRECTORIES "${upstream}/pose_graph/src")

target_compile_options(vins_core PRIVATE -O3 -Wall)
# Upstream code is left as is, warnings included.
file(GLOB_RECURSE upstream_sources ${upstream}/*.cc ${upstream}/*.cpp)
set_source_files_properties(${upstream_sources} PROPERTIES COMPILE_OPTIONS -w)
target_link_libraries(vins_core PRIVATE Ceres::ceres ${OpenCV_LIBS} Eigen3::Eigen)
if(ANDROID)
    target_link_libraries(vins_core PRIVATE log)
endif()
# The version script below picks the exported symbols among these.
set_source_files_properties(src/vins_capi.cpp PROPERTIES COMPILE_OPTIONS -fvisibility=default)
# Only the C API is exported; Ceres, OpenCV and the C++ runtime symbols of the
# static libraries stay local.
target_link_options(vins_core PRIVATE
    "-Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/vins_core.map"
    "-Wl,--exclude-libs,ALL"
    "-Wl,--no-undefined"
    "-Wl,--strip-debug"
)
set_target_properties(vins_core PROPERTIES LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/vins_core.map")

install(TARGETS vins_core LIBRARY DESTINATION lib)
install(FILES include/vins_capi.h DESTINATION include)
