
find_package(OpenGL REQUIRED)
include(FetchContent)

message(STATUS "Building qu3e demo")

FetchContent_Declare(
		glfw
		GIT_REPOSITORY https://github.com/glfw/glfw
		GIT_TAG 3.4
		GIT_PROGRESS TRUE
)

FetchContent_Declare(
		glad
		GIT_REPOSITORY https://github.com/Dav1dde/glad
		GIT_TAG v2.0.8
)

FetchContent_MakeAvailable(glfw glad)

add_subdirectory("${glad_SOURCE_DIR}/cmake" glad_cmake)
glad_add_library(glad_opengl STATIC LOADER API gl:compatibility=2.0 EXTENSIONS NONE)

set(demo_srcs
		clock.cpp
		renderer.cpp
		main.cpp
)

set(demo_hdrs
		clock.hpp
		renderer.hpp
)

add_executable(
		demo
		${demo_srcs}
		${demo_hdrs}
)

target_include_directories(
		demo
		PRIVATE
		${phew_SOURCE_DIR}
		${GLAD_INCLUDE_DIRS}
		${glfw_INCLUDE_DIR}
)

target_link_libraries(
		demo
		PUBLIC
		phew
		glad_opengl
		glfw
)
