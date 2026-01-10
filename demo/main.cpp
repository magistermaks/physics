//--------------------------------------------------------------------------------------------------
/**
@file	main.cpp

@author	Randy Gaul
@date	10/10/2014

	Copyright (c) 2014 Randy Gaul http://www.randygaul.net

	This software is provided 'as-is', without any express or implied
	warranty. In no event will the authors be held liable for any damages
	arising from the use of this software.

	Permission is granted to anyone to use this software for any purpose,
	including commercial applications, and to alter it and redistribute it
	freely, subject to the following restrictions:
		1. The origin of this software must not be misrepresented; you must not
			 claim that you wrote the original software. If you use this software
			 in a product, an acknowledgment in the product documentation would be
			 appreciated but is not required.
		2. Altered source versions must be plainly marked as such, and must not
			 be misrepresented as being the original software.
		3. This notice may not be removed or altered from any source distribution.
*/
//--------------------------------------------------------------------------------------------------

#include <glad/gl.h>
#include <src/collision/q3Box.h>
#include <src/dynamics/q3Body.h>
#include <src/scene/q3Scene.h>

#include "Clock.h"
#include "renderer.hpp"

void UpdateScene( q3Scene& scene, f32 time, f32 dt )
{
	static f32 accumulator = 0;
	accumulator += time;

	accumulator = q3Clamp01( accumulator );
	while ( accumulator >= dt )
	{
		scene.Step( );
		accumulator -= dt;
	}
}

int main( )
{
	auto* renderer = new LegacyDebugRenderer(1000, 600, "Physics Demo");

	float acc = 0;
	Clock clock;
	float dt = 1.0f / 60.0f;
	q3Scene scene (dt);

	scene.SetAllowSleep( true );
	scene.SetEnableFriction( true );
	scene.SetIterations( 10 );

	q3BodyDef bodyDef;
	q3Body* body = scene.CreateBody( bodyDef );

	q3BoxDef boxDef;
	boxDef.SetRestitution( 0 );
	q3Transform tx;
	q3Identity( tx );
	boxDef.Set( tx, q3Vec3( 50.0f, 1.0f, 50.0f ) );
	body->AddBox( boxDef );

	while (!renderer->ShouldQuit()) {

		f32 time = clock.Start();
		UpdateScene(scene, time, dt);

		acc += dt;

		if ( acc > 0.3f )
		{
			acc = 0;

			q3BodyDef bodyDef;
			bodyDef.position.Set( 0.0f, 3.0f, 0.0f );
			bodyDef.axis.Set( q3RandomFloat( -1.0f, 1.0f ), q3RandomFloat( -1.0f, 1.0f ), q3RandomFloat( -1.0f, 1.0f ) );
			bodyDef.angle = q3PI * q3RandomFloat( -1.0f, 1.0f );
			bodyDef.bodyType = eDynamicBody;
			bodyDef.angularVelocity.Set( q3RandomFloat( 1.0f, 3.0f ), q3RandomFloat( 1.0f, 3.0f ), q3RandomFloat( 1.0f, 3.0f ) );
			bodyDef.angularVelocity *= q3Sign( q3RandomFloat( -1.0f, 1.0f ) );
			bodyDef.linearVelocity.Set( q3RandomFloat( 1.0f, 3.0f ), q3RandomFloat( 1.0f, 3.0f ), q3RandomFloat( 1.0f, 3.0f ) );
			bodyDef.linearVelocity *= q3Sign( q3RandomFloat( -1.0f, 1.0f ) );
			q3Body* body = scene.CreateBody( bodyDef );

			q3Transform tx;
			q3Identity( tx );
			q3BoxDef boxDef;
			boxDef.Set( tx, q3Vec3( 0.5f, 0.5f, 0.5f ) );
			body->AddBox( boxDef );
		}

		clock.Stop();

		// render current state
		glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
		scene.Render(renderer);

		renderer->Flush();

	}


}
