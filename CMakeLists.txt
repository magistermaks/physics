cmake_minimum_required(VERSION 3.20)
project(qu3e)

set(CMAKE_CXX_STANDARD 11)
set(qu3e_version 1.1)

option(qu3e_build_shared "Build qu3e shared libraries" OFF)
option(qu3e_build_static "Build qu3e static libraries" ON)
option(qu3e_build_demo "Build qu3e demo" ON)

add_subdirectory(src)

# Only try building tests if we are the outer project
if (PROJECT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
	add_subdirectory(demo)
endif()
