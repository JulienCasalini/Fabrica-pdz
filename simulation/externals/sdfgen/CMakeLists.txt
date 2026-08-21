cmake_minimum_required(VERSION 2.6)
Project("sdfgen")

# Set the build type.  Options are:
#  Coverage       : w/ debug symbols, w/o optimization, w/ code-coverage
#  Debug          : w/ debug symbols, w/o optimization
#  Release        : w/o debug symbols, w/ optimization
#  RelWithDebInfo : w/ debug symbols, w/ optimization
#  MinSizeRel     : w/o debug symbols, w/ optimization, stripped binaries

# SET(CMAKE_BUILD_TYPE Coverage)
SET(CMAKE_BUILD_TYPE Release)

#set the default path for built executables to the "bin" directory
set(EXECUTABLE_OUTPUT_PATH ${CMAKE_CURRENT_BINARY_DIR}/bin)

#These flags might not work on every system, especially the release flags, comment out as needed
set(CMAKE_CXX_FLAGS "-O3")
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -g")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

# VTK is used only by the disabled sdfgen command-line program, not by the
# makelevelset library linked into RedMax.  Keep it opt-in so a workstation's
# unrelated VTK installation cannot change the extension's dependency set.
option(SDFGEN_WITH_VTK "Build sdfgen with optional VTK support" OFF)
if(SDFGEN_WITH_VTK)
	find_package(VTK REQUIRED)
	set(HAVE_VTK 1)
endif()

#Generates config.h replacing expressions in config.h.in with actual values
configure_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/config.h.in"
  "${CMAKE_CURRENT_BINARY_DIR}/config.h"
)

# add_executable(${PROJECT_NAME} main.cpp  makelevelset3.cpp)
add_library(${PROJECT_NAME} makelevelset3.h makelevelset3.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")

if(SDFGEN_WITH_VTK)
	include_directories(${VTK_INCLUDE_DIRS})
	target_link_libraries(${PROJECT_NAME} ${VTK_LIBRARIES})
endif()
