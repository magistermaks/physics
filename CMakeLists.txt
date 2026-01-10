cmake_minimum_required(VERSION 3.20)
project(phew)

set(CMAKE_CXX_STANDARD 11)

file(GLOB_RECURSE PHEW_SOURCES "src/phew/*.cpp")

add_library(phew STATIC
		${PHEW_SOURCES}
)

target_include_directories(phew PUBLIC
		src/
)

# Only try building tests if we are the outer project
if (PROJECT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
	add_subdirectory(demo)
endif()
