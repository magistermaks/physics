#pragma once

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <phew/phew.hpp>

using namespace phew;

struct Camera {
	float position[3] = {0.0f, 5.0f, 20.0f};
	float target[3] = {0.0f, 0.0f, 0.0f};
};

struct Light {
	float ambient[4] = {1.0f, 1.0f, 1.0f, 0.5f};
	float diffuse[4] = {1.0f, 1.0f, 1.0f, 1.0f};
	float specular[4] = {1.0f, 1.0f, 1.0f, 1.0f};
};

class LegacyDebugRenderer : public Render {

  private:

	Camera camera;
	Light light;

	f32 cx, cy, cz;
	f32 sx, sy, sz;
	f32 nx, ny, nz;

	GLFWwindow* window;

	void onResize(int width, int height);
	static void onWindowResizeCallback(GLFWwindow* window, int width, int height);
	void setupWindow(int width, int height, const char* title);
	void setupOpenGL();

  public:

	LegacyDebugRenderer(int width, int height, const char* title);

	void setColor(f32 r, f32 g, f32 b) override;
	void setPosition(f32 x, f32 y, f32 z) override;
	void setScale(f32 sx, f32 sy, f32 sz) override;
	void drawLine(f32 x, f32 y, f32 z) override;
	void drawTriangle(f32 x1, f32 y1, f32 z1, f32 x2, f32 y2, f32 z2, f32 x3, f32 y3, f32 z3) override;
	void setNormal(f32 x, f32 y, f32 z) override;
	void drawPoint() override;

	void flush() const;
	bool shouldQuit() const;
};