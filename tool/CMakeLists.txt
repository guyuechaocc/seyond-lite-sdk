cmake_minimum_required(VERSION 3.10)

project(tool)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR})

option(BUILD_PCL_TOOL "Build pcl tool" OFF)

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

# pcd_saver tool
add_executable(pcd_saver
    pcd_saver.cc
  )
target_link_libraries(pcd_saver
  ${Seyond_LIBRARIES}
)

# raw_recorder tool
add_executable(raw_recorder
  raw_recorder.cc
)
target_link_libraries(raw_recorder
  ${Seyond_LIBRARIES}
)

# packet_monitor tool
add_executable(packet_monitor
  packet_monitor.cc
)
target_link_libraries(packet_monitor
  ${Seyond_LIBRARIES}
)


if(BUILD_PCL_TOOL)
  find_package(PCL REQUIRED)
  include_directories(${PCL_INCLUDE_DIRS})

  add_executable(pcl_viewer
    pcl_viewer.cc
  )

  target_link_libraries(pcl_viewer
    ${Seyond_LIBRARIES}
    ${PCL_LIBRARIES}
  )

  add_executable(pcl_pcd_saver
    pcl_pcd_saver.cc
  )
  target_link_libraries(pcl_pcd_saver
    ${Seyond_LIBRARIES}
    ${PCL_LIBRARIES}
  )

endif()
