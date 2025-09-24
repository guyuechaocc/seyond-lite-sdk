cmake_minimum_required(VERSION 3.10)

project(seyond_driver VERSION 1.0.0 LANGUAGES CXX)

option(ENABLE_PCAP_SOURCE "Enable pcap input" OFF)
option(ENABLE_TRANSFORM "Enable transform" OFF)
option(ENABLE_CRC_CHECK "Enable CRC check" OFF)
option(ENABLE_CRC_HW "Enable CRC hardware acceleration" OFF)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR})
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR})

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
else()
  list(APPEND EXTERNAL_LIBS pthread)
endif()

if(ENABLE_PCAP_SOURCE)
  add_compile_options(-DENABLE_PCAP_SOURCE)
  list(APPEND EXTERNAL_LIBS pcap)
endif()

if(ENABLE_TRANSFORM)
  add_compile_options(-DENABLE_TRANSFORM)
  find_package(Eigen3 REQUIRED)
  include_directories(${EIGEN3_INCLUDE_DIRS})
endif()

if(ENABLE_CRC_CHECK)
  add_compile_options(-DENABLE_CRC_CHECK)
  if(ENABLE_CRC_HW)
    if(MSVC)
      add_definitions(-DHAVE_SSE42)
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" OR CROSS_COMPILE_ARCH STREQUAL "aarch64")
      add_definitions(-DHAVE_ARM_CRC)
      message("enabling ARMv8-A CRC hardware acceleration.")
      set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=armv8-a+crc -mtune=cortex-a53")
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64")
      message("enabling SSE4.2 for CRC hardware acceleration.")
      add_definitions(-DHAVE_SSE42)
      set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -msse4.2")
    else()
      message("Unsupported architecture for CRC hardware acceleration.")
    endif()
  endif()

endif()

include_directories(
  ${CMAKE_SOURCE_DIR}
  ${CMAKE_SOURCE_DIR}/..
)

find_package(pybind11 REQUIRED)

pybind11_add_module(seyond_driver bindings.cc)

target_link_libraries(seyond_driver PRIVATE ${EXTERNAL_LIBS})
