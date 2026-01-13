cmake_minimum_required(VERSION 3.10)

project(demo)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR})

if(MSVC)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /Wall")
  set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} /Od /Zi")
  set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /O2 /MT")
else()
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall")
  set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -g")
  set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O2 -s")
endif()

find_package(Seyond QUIET)

if (Seyond_FOUND)
  message(STATUS "Found seyond: ${Seyond_VERSION}")
  message(STATUS "seyond include dirs: ${Seyond_INCLUDE_DIRS}")
  message(STATUS "seyond libraries: ${Seyond_LIBRARIES}")
else()
  message("Could not find installed seyond, using source code directly.")
  set(Seyond_INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/../")
  set(Seyond_LIBRARIES "pthread")
endif()

include_directories(
  ${CMAKE_SOURCE_DIR}
  ${Seyond_INCLUDE_DIRS}
)

add_executable(demo
  demo.cc
)
target_link_libraries(demo
  ${Seyond_LIBRARIES}
)
