cmake_minimum_required(VERSION 3.10)

project(seyond VERSION 1.0.16 LANGUAGES CXX)

option(BUILD_DEMO "Build demo" ON)
option(BUILD_TOOL "Build tool" ON)
option(BUILD_PCL_TOOL "Build pcl tool" OFF)

option(ENABLE_PCAP_SOURCE "Enable pcap input" OFF)
option(ENABLE_TRANSFORM "Enable transform" OFF)
option(ENABLE_CRC_CHECK "Enable CRC check" ON)
option(ENABLE_CRC_HW "Enable CRC hardware acceleration" ON)
option(ENABLE_CUDA "Enable CUDA support" OFF)


set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/lib)


set(CMAKE_INSTALL_PREFIX /usr/local)
set(INSTALL_INCLUDE_DIR ${CMAKE_INSTALL_PREFIX}/include)
set(INSTALL_CMAKE_DIR ${CMAKE_INSTALL_PREFIX}/lib/cmake/${PROJECT_NAME})

set(EXTERNAL_LIBS "")

if(MSVC)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /Wall")
  set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} /Od /Zi")
  set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /O2 /MT")
else()
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall")
  set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -g")
  set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O2 -s")
endif()

if(WIN32)
  list(APPEND EXTERNAL_LIBS ws2_32)
else()
  if(DEFINED ENV{QNX_HOST} AND DEFINED ENV{QNX_TARGET})
    list(APPEND EXTERNAL_LIBS socket)
  else()
    list(APPEND EXTERNAL_LIBS pthread)
  endif()
endif()

if(ENABLE_PCAP_SOURCE)
  add_definitions(-DENABLE_PCAP_SOURCE)
  list(APPEND EXTERNAL_LIBS libpcap.a)
endif()

if(ENABLE_TRANSFORM)
  add_definitions(-DENABLE_TRANSFORM)
  find_package(Eigen3 REQUIRED)
  include_directories(${EIGEN3_INCLUDE_DIRS})
endif()

if(ENABLE_CRC_CHECK)
  add_definitions(-DENABLE_CRC_CHECK)
  if(ENABLE_CRC_HW)
    if(MSVC)
      add_definitions(-DHAVE_SSE42)
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" OR CROSS_COMPILE_ARCH STREQUAL "aarch64")
      message("enabling ARMv8-A CRC hardware acceleration.")
      add_definitions(-DHAVE_ARM_CRC)
      add_compile_options(-march=armv8-a+crc -mtune=cortex-a53)
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64")
      message("enabling SSE4.2 for CRC hardware acceleration.")
      add_definitions(-DHAVE_SSE42)
      add_compile_options(-msse4.2)
    else()
      message("Unsupported architecture for CRC hardware acceleration.")
    endif()
  endif()

endif()

include_directories(
  ${CMAKE_SOURCE_DIR}
)

if(ENABLE_CUDA)
  enable_language(CUDA)
  add_definitions(-DENABLE_CUDA)
  find_package(CUDAToolkit REQUIRED)
  list(APPEND EXTERNAL_LIBS CUDA::cudart)
  if (NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 70)
  endif()
  set(CMAKE_CUDA_STANDARD 14)
  set(CMAKE_CUDA_STANDARD_REQUIRED ON)
  set(CMAKE_CUDA_FLAGS "${CMAKE_CUDA_FLAGS} -O3")
  set(CPP_EXE_FILES
      example/demo.cc
      tool/pcd_saver.cc
      tool/raw_recorder.cc
      tool/packet_monitor.cc
      tool/pcl_viewer.cc
      tool/pcl_pcd_saver.cc
  )
  set_source_files_properties(${CPP_EXE_FILES} PROPERTIES LANGUAGE CUDA)
endif()

if(BUILD_DEMO)
  add_executable(demo
    example/demo.cc
  )
  set_target_properties(demo PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/example
  )
  target_link_libraries(demo
    ${EXTERNAL_LIBS}
  )
endif()

if(BUILD_TOOL)
  add_executable(pcd_saver
    tool/pcd_saver.cc
  )
  set_target_properties(pcd_saver PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/tool
  )
  target_link_libraries(pcd_saver
    ${EXTERNAL_LIBS}
  )

  add_executable(raw_recorder
    tool/raw_recorder.cc
  )
  set_target_properties(raw_recorder PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/tool
  )
  target_link_libraries(raw_recorder
    ${EXTERNAL_LIBS}
  )

  add_executable(packet_monitor
    tool/packet_monitor.cc
  )
  set_target_properties(packet_monitor PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/tool
  )
  target_link_libraries(packet_monitor
    ${EXTERNAL_LIBS}
  )
endif()

if(BUILD_PCL_TOOL)
  find_package(PCL REQUIRED)
  include_directories(${PCL_INCLUDE_DIRS})
  list(APPEND EXTERNAL_LIBS ${PCL_LIBRARIES})

  add_executable(pcl_viewer
    tool/pcl_viewer.cc
  )
  set_target_properties(pcl_viewer PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/tool
  )
  target_link_libraries(pcl_viewer
    ${EXTERNAL_LIBS}
  )

  add_executable(pcl_pcd_saver
    tool/pcl_pcd_saver.cc
  )
  set_target_properties(pcl_pcd_saver PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/tool
  )
  target_link_libraries(pcl_pcd_saver
    ${EXTERNAL_LIBS}
  )

endif()

if(UNIX)
  # CMake
  configure_file(
    cmake/SeyondConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cmake/SeyondConfig.cmake
    @ONLY
  )

  # Install
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/cmake/SeyondConfig.cmake
    DESTINATION ${INSTALL_CMAKE_DIR}
  )

  install(DIRECTORY seyond/
    DESTINATION ${INSTALL_INCLUDE_DIR}/seyond
  )
endif(UNIX)
