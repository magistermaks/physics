#pragma once
#include <math.h>
#include <stdexcept>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <src/debug/q3Render.h>

struct  Camera
{
	float position[ 3 ] = { 0.0f, 5.0f, 20.0f };
	float target[ 3 ] = { 0.0f, 0.0f, 0.0f };
};

struct Light
{
	float ambient[ 4 ] = { 1.0f, 1.0f, 1.0f, 0.5f };
	float diffuse[ 4 ] = { 0.2f, 0.4f, 0.7f, 1.0f };
	float specular[ 4 ] = { 1.0f, 1.0f, 1.0f, 1.0f };
};

inline void gluMakeIdentityf(GLfloat m[16])
{
	m[0+4*0] = 1; m[0+4*1] = 0; m[0+4*2] = 0; m[0+4*3] = 0;
	m[1+4*0] = 0; m[1+4*1] = 1; m[1+4*2] = 0; m[1+4*3] = 0;
	m[2+4*0] = 0; m[2+4*1] = 0; m[2+4*2] = 1; m[2+4*3] = 0;
	m[3+4*0] = 0; m[3+4*1] = 0; m[3+4*2] = 0; m[3+4*3] = 1;
}

inline void gluMakeIdentityd(GLdouble m[16])
{
	m[0+4*0] = 1; m[0+4*1] = 0; m[0+4*2] = 0; m[0+4*3] = 0;
	m[1+4*0] = 0; m[1+4*1] = 1; m[1+4*2] = 0; m[1+4*3] = 0;
	m[2+4*0] = 0; m[2+4*1] = 0; m[2+4*2] = 1; m[2+4*3] = 0;
	m[3+4*0] = 0; m[3+4*1] = 0; m[3+4*2] = 0; m[3+4*3] = 1;
}

inline void gluPerspective(GLdouble fovy, GLdouble aspect, GLdouble zNear, GLdouble zFar)
{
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

inline void normalize(float v[3])
{
	float r;

	r = sqrt( v[0]*v[0] + v[1]*v[1] + v[2]*v[2] );
	if (r == 0.0) return;

	v[0] /= r;
	v[1] /= r;
	v[2] /= r;
}

inline void cross(float v1[3], float v2[3], float result[3])
{
	result[0] = v1[1]*v2[2] - v1[2]*v2[1];
	result[1] = v1[2]*v2[0] - v1[0]*v2[2];
	result[2] = v1[0]*v2[1] - v1[1]*v2[0];
}

inline void gluLookAt(GLdouble eyex, GLdouble eyey, GLdouble eyez, GLdouble centerx,
	  GLdouble centery, GLdouble centerz, GLdouble upx, GLdouble upy,
	  GLdouble upz)
{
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

class LegacyDebugRenderer : public q3Render {

	private:

		Camera camera;
		Light light;

		f32 x_, y_, z_;
		f32 sx_, sy_, sz_;
		f32 nx_, ny_, nz_;

		GLFWwindow* window;

		void onResize(int width, int height) {
			f32 aspectRatio = (f32)width / (f32)height;
			glViewport( 0, 0, width, height );
			glMatrixMode( GL_PROJECTION );
			glLoadIdentity( );
			gluPerspective( 45.0f, aspectRatio, 0.1f, 10000.0f );
			glMatrixMode( GL_MODELVIEW );
			glLoadIdentity( );
			gluLookAt(
				camera.position[ 0 ], camera.position[ 1 ], camera.position[ 2 ],
				camera.target[ 0 ], camera.target[ 1 ], camera.target[ 2 ],
				0.0f, 1.0f, 0.0f
				);
		}

		static void onWindowResizeCallback(GLFWwindow* window, int width, int height) {
			reinterpret_cast<LegacyDebugRenderer*>(glfwGetWindowUserPointer(window))->onResize(width, height);
		}

		void setupWindow(int width, int height, const char* title) {
			glfwInit();
			window = glfwCreateWindow(width, height, title, nullptr, nullptr);

			if (window == nullptr) {
				throw std::runtime_error {"Unable to create debug renderer window!"};
			}

			glfwSetWindowUserPointer(window, this);
			glfwMakeContextCurrent(window);
			glfwSetWindowSizeCallback( window, onWindowResizeCallback );

			gladLoadGL(glfwGetProcAddress);

			// chow how big the window really is
			glfwGetWindowSize( window, &width, &height );
			onResize(width, height);
		}

		void setupOpenGL()
		{
			// Setup all the open-gl states we want to use (ones that don't change in the lifetime of the application)
			// Note: These can be changed anywhere, but generally we don't change the back buffer color
			glClearColor( 0.0f, 0.0f, 0.0f, 0.0f );
			glEnable( GL_CULL_FACE );
			glEnable( GL_DEPTH_TEST );
			glCullFace( GL_BACK );
			glFrontFace( GL_CCW );
			glBlendFunc( GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA );
			glEnable( GL_BLEND );

			// Used FFP to setup lights
			float floats[ 4 ];
			for ( i32 i = 0; i < 4; ++i )
				floats[ i ] = (float)light.ambient[ i ];
			glLightfv( GL_LIGHT0, GL_AMBIENT, floats );
			for ( i32 i = 0; i < 4; ++i )
				floats[ i ] = (float)light.diffuse[ i ];
			glLightfv( GL_LIGHT0, GL_DIFFUSE, floats );
			for ( i32 i = 0; i < 4; ++i )
				floats[ i ] = (float)light.specular[ i ];
			glLightfv( GL_LIGHT0, GL_SPECULAR, floats );
			for ( i32 i = 0; i < 3; ++i )
				floats[ i ] = (float)camera.position[ i ];
			glLightfv( GL_LIGHT0, GL_POSITION, floats );
			glEnable( GL_LIGHT0 );
			glColorMaterial( GL_FRONT, GL_AMBIENT_AND_DIFFUSE );
		}

	public:

		LegacyDebugRenderer(int width, int height, const char* title)
		{
			setupWindow(width, height, title);
			setupOpenGL();
		}

		void SetPenColor( f32 r, f32 g, f32 b, f32 a = 1.0f ) override
		{
			Q3_UNUSED( a );
			glColor3f( (float)r, (float)g, (float)b );
		}

		void SetPenPosition( f32 x, f32 y, f32 z ) override
		{
			x_ = x, y_ = y, z_ = z;
		}

		void SetScale( f32 sx, f32 sy, f32 sz ) override
		{
			glPointSize( (float)sx );
			sx_ = sx, sy_ = sy, sz_ = sz;
		}

		void Line( f32 x, f32 y, f32 z ) override
		{
			glBegin( GL_LINES );
			glVertex3f( (float)x_, (float)y_, (float)z_ );
			glVertex3f( (float)x, (float)y, (float)z );
			SetPenPosition( x, y, z );
			glEnd( );
		}

		void Triangle(
			f32 x1, f32 y1, f32 z1,
			f32 x2, f32 y2, f32 z2,
			f32 x3, f32 y3, f32 z3
			) override
		{
			glEnable( GL_LIGHTING );
			glBegin( GL_TRIANGLES );
			glNormal3f( (float)nx_, (float)ny_, (float)nz_ );
			glColor4f( 0.2f, 0.4f, 0.7f, 0.5f );
			glVertex3f( (float)x1, (float)y1, (float)z1 );
			glVertex3f( (float)x2, (float)y2, (float)z2 );
			glVertex3f( (float)x3, (float)y3, (float)z3 );
			glEnd( );
			glDisable( GL_LIGHTING );
		}

		void SetTriNormal( f32 x, f32 y, f32 z ) override
		{
			nx_ = x;
			ny_ = y;
			nz_ = z;
		}

		void Point( ) override
		{
			glBegin( GL_POINTS );
			glVertex3f( (float)x_, (float)y_, (float)z_ );
			glEnd( );
		}

		void Flush() const {
			glfwSwapBuffers( window );
			glfwPollEvents( );
		}

		bool ShouldQuit() const {
			return glfwWindowShouldClose( window );
		}
};