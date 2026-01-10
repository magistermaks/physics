#pragma once

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <src/debug/q3Render.hpp>

struct Camera {
	float position[3] = {0.0f, 5.0f, 20.0f};
	float target[3] = {0.0f, 0.0f, 0.0f};
};

struct Light {
	float ambient[4] = {1.0f, 1.0f, 1.0f, 0.5f};
	float diffuse[4] = {0.2f, 0.4f, 0.7f, 1.0f};
	float specular[4] = {1.0f, 1.0f, 1.0f, 1.0f};
};

class LegacyDebugRenderer : public q3Render {

  private:

	Camera camera;
	Light light;

	f32 x_, y_, z_;
	f32 sx_, sy_, sz_;
	f32 nx_, ny_, nz_;

	GLFWwindow* window;

	void onResize(int width, int height);
	static void onWindowResizeCallback(GLFWwindow* window, int width, int height);
	void setupWindow(int width, int height, const char* title);
	void setupOpenGL();

  public:

	LegacyDebugRenderer(int width, int height, const char* title);

	void SetPenColor(f32 r, f32 g, f32 b, f32 a = 1.0f) override;
	void SetPenPosition(f32 x, f32 y, f32 z) override;
	void SetScale(f32 sx, f32 sy, f32 sz) override;
	void Line(f32 x, f32 y, f32 z) override;
	void Triangle(f32 x1, f32 y1, f32 z1, f32 x2, f32 y2, f32 z2, f32 x3, f32 y3, f32 z3) override;
	void SetTriNormal(f32 x, f32 y, f32 z) override;
	void Point() override;

	void Flush() const;
	bool ShouldQuit() const;
};