#include "renderer.hpp"

#include <cmath>
#include <glad/gl.h>
#include <stdexcept>

static void gluMakeIdentityf(GLfloat m[16]) {
	m[0 + 4 * 0] = 1;
	m[0 + 4 * 1] = 0;
	m[0 + 4 * 2] = 0;
	m[0 + 4 * 3] = 0;
	m[1 + 4 * 0] = 0;
	m[1 + 4 * 1] = 1;
	m[1 + 4 * 2] = 0;
	m[1 + 4 * 3] = 0;
	m[2 + 4 * 0] = 0;
	m[2 + 4 * 1] = 0;
	m[2 + 4 * 2] = 1;
	m[2 + 4 * 3] = 0;
	m[3 + 4 * 0] = 0;
	m[3 + 4 * 1] = 0;
	m[3 + 4 * 2] = 0;
	m[3 + 4 * 3] = 1;
}

static void gluMakeIdentityd(GLdouble m[16]) {
	m[0 + 4 * 0] = 1;
	m[0 + 4 * 1] = 0;
	m[0 + 4 * 2] = 0;
	m[0 + 4 * 3] = 0;
	m[1 + 4 * 0] = 0;
	m[1 + 4 * 1] = 1;
	m[1 + 4 * 2] = 0;
	m[1 + 4 * 3] = 0;
	m[2 + 4 * 0] = 0;
	m[2 + 4 * 1] = 0;
	m[2 + 4 * 2] = 1;
	m[2 + 4 * 3] = 0;
	m[3 + 4 * 0] = 0;
	m[3 + 4 * 1] = 0;
	m[3 + 4 * 2] = 0;
	m[3 + 4 * 3] = 1;
}

static void gluPerspective(GLdouble fovy, GLdouble aspect, GLdouble zNear, GLdouble zFar) {
	GLdouble m[4][4];
	double sine, cotangent, deltaZ;
	double radians = fovy / 2 * M_PI / 180;

	deltaZ = zFar - zNear;
	sine = sin(radians);
	if ((deltaZ == 0) || (sine == 0) || (aspect == 0)) {
		return;
	}
	cotangent = cos(radians) / sine;

	gluMakeIdentityd(&m[0][0]);
	m[0][0] = cotangent / aspect;
	m[1][1] = cotangent;
	m[2][2] = -(zFar + zNear) / deltaZ;
	m[2][3] = -1;
	m[3][2] = -2 * zNear * zFar / deltaZ;
	m[3][3] = 0;
	glMultMatrixd(&m[0][0]);
}

static void normalize(float v[3]) {
	float r;

	r = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
	if (r == 0.0)
		return;

	v[0] /= r;
	v[1] /= r;
	v[2] /= r;
}

static void cross(float v1[3], float v2[3], float result[3]) {
	result[0] = v1[1] * v2[2] - v1[2] * v2[1];
	result[1] = v1[2] * v2[0] - v1[0] * v2[2];
	result[2] = v1[0] * v2[1] - v1[1] * v2[0];
}

static void gluLookAt(GLdouble eyex, GLdouble eyey, GLdouble eyez, GLdouble centerx,
					  GLdouble centery, GLdouble centerz, GLdouble upx, GLdouble upy,
					  GLdouble upz) {
	float forward[3], side[3], up[3];
	GLfloat m[4][4];

	forward[0] = centerx - eyex;
	forward[1] = centery - eyey;
	forward[2] = centerz - eyez;

	up[0] = upx;
	up[1] = upy;
	up[2] = upz;

	normalize(forward);

	/* Side = forward x up */
	cross(forward, up, side);
	normalize(side);

	/* Recompute up as: up = side x forward */
	cross(side, forward, up);

	gluMakeIdentityf(&m[0][0]);
	m[0][0] = side[0];
	m[1][0] = side[1];
	m[2][0] = side[2];

	m[0][1] = up[0];
	m[1][1] = up[1];
	m[2][1] = up[2];

	m[0][2] = -forward[0];
	m[1][2] = -forward[1];
	m[2][2] = -forward[2];

	glMultMatrixf(&m[0][0]);
	glTranslated(-eyex, -eyey, -eyez);
}

/*
 * class LegacyDebugRenderer
 */

void LegacyDebugRenderer::onResize(int width, int height) {
	f32 aspectRatio = (f32) width / (f32) height;
	glViewport(0, 0, width, height);
	glMatrixMode(GL_PROJECTION);
	glLoadIdentity();
	gluPerspective(45.0f, aspectRatio, 0.1f, 10000.0f);
	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();
	gluLookAt(
		camera.position[0], camera.position[1], camera.position[2],
		camera.target[0], camera.target[1], camera.target[2],
		0.0f, 1.0f, 0.0f);
}

void LegacyDebugRenderer::onWindowResizeCallback(GLFWwindow* window, int width, int height) {
	reinterpret_cast<LegacyDebugRenderer*>(glfwGetWindowUserPointer(window))->onResize(width, height);
}

void LegacyDebugRenderer::setupWindow(int width, int height, const char* title) {
	glfwInit();
	window = glfwCreateWindow(width, height, title, nullptr, nullptr);

	if (window == nullptr) {
		throw std::runtime_error{"Unable to create debug renderer window!"};
	}

	glfwSetWindowUserPointer(window, this);
	glfwMakeContextCurrent(window);
	glfwSetWindowSizeCallback(window, onWindowResizeCallback);

	gladLoadGL(glfwGetProcAddress);

	// chow how big the window really is
	glfwGetWindowSize(window, &width, &height);
	onResize(width, height);
}

void LegacyDebugRenderer::setupOpenGL() {
	// Setup all the open-gl states we want to use (ones that don't change in the lifetime of the application)
	// Note: These can be changed anywhere, but generally we don't change the back buffer color
	glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
	glEnable(GL_CULL_FACE);
	glEnable(GL_DEPTH_TEST);
	glCullFace(GL_BACK);
	glFrontFace(GL_CCW);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glEnable(GL_BLEND);
	glEnable(GL_COLOR_MATERIAL);

	// Used FFP to setup lights
	glLightfv(GL_LIGHT0, GL_AMBIENT, light.ambient);
	glLightfv(GL_LIGHT0, GL_DIFFUSE, light.diffuse);
	glLightfv(GL_LIGHT0, GL_SPECULAR, light.specular);
	glLightfv(GL_LIGHT0, GL_POSITION, camera.position);
	glEnable(GL_LIGHT0);
	glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
}

LegacyDebugRenderer::LegacyDebugRenderer(int width, int height, const char* title) {
	setupWindow(width, height, title);
	setupOpenGL();
}

void LegacyDebugRenderer::setColor(f32 r, f32 g, f32 b) {
	glColor3f(r, g, b);
}

void LegacyDebugRenderer::setPosition(f32 x, f32 y, f32 z) {
	cx = x, cy = y, cz = z;
}

void LegacyDebugRenderer::setScale(f32 x, f32 y, f32 z) {
	glPointSize(x);
	sx = x, sy = y, sz = z;
}

void LegacyDebugRenderer::drawLine(f32 x, f32 y, f32 z) {
	glBegin(GL_LINES);
	glVertex3f(cx, cy, cz);
	glVertex3f(x, y, z);
	setPosition(x, y, z);
	glEnd();
}

void LegacyDebugRenderer::drawTriangle(f32 x1, f32 y1, f32 z1, f32 x2, f32 y2, f32 z2, f32 x3, f32 y3, f32 z3) {
	glEnable(GL_LIGHTING);
	glBegin(GL_TRIANGLES);
		glNormal3f(nx, ny, nz);
		glVertex3f(x1, y1, z1);
		glVertex3f(x2, y2, z2);
		glVertex3f(x3, y3, z3);
	glEnd();
	glDisable(GL_LIGHTING);
}

void LegacyDebugRenderer::setNormal(f32 x, f32 y, f32 z) {
	nx = x;
	ny = y;
	nz = z;
}

void LegacyDebugRenderer::drawPoint() {
	glBegin(GL_POINTS);
	glVertex3f(cx, cy, cz);
	glEnd();
}

void LegacyDebugRenderer::flush() const {
	glfwSwapBuffers(window);
	glfwPollEvents();
}

bool LegacyDebugRenderer::shouldQuit() const {
	return glfwWindowShouldClose(window);
}