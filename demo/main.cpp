//	Copyright (c) 2014 Randy Gaul http://www.randygaul.net
//
//	This software is provided 'as-is', without any express or implied
//	warranty. In no event will the authors be held liable for any damages
//	arising from the use of this software.
//
//	Permission is granted to anyone to use this software for any purpose,
//	including commercial applications, and to alter it and redistribute it
//	freely, subject to the following restrictions:
//	  1. The origin of this software must not be misrepresented; you must not
//	     claim that you wrote the original software. If you use this software
//	     in a product, an acknowledgment in the product documentation would be
//	     appreciated but is not required.
//	  2. Altered source versions must be plainly marked as such, and must not
//	     be misrepresented as being the original software.
//	  3. This notice may not be removed or altered from any source distribution.

#include <glad/gl.h>

#include "clock.hpp"
#include "renderer.hpp"

void updateScene(Scene& scene, f32 time, f32 dt) {
	static f32 accumulator = 0;
	accumulator += time;

	accumulator = clamp01(accumulator);
	while (accumulator >= dt) {
		scene.step();
		accumulator -= dt;
	}
}

int main() {

	auto* renderer = new LegacyDebugRenderer(1000, 600, "Physics Demo");

	float acc = 0;
	int count = 0;
	Clock clock;
	float dt = 1.0f / 60.0f;
	Scene scene(dt);
	bool printDone = true;

	scene.setAllowSleep(true);
	scene.setEnableFriction(true);
	scene.setIterations(10);

	{
		BodyDef bodyDef;
		Body* body = scene.createBody(bodyDef);

		BoxDef boxDef;
		boxDef.setRestitution(0);
		boxDef.setExtents(50, 1, 50);
		body->addBox(boxDef);
	}

	while (!renderer->shouldQuit()) {

		f32 time = clock.Start();
		updateScene(scene, time, dt);

		if (!scene.isAnyAwake() && printDone && count >= 200) {
			printDone = false;
			printf("Reached stable state.\n");
		}

		acc += dt;

		if (acc > 0.1f && (count < 200)) {
			acc = 0;
			count ++;

			BodyDef bodyDef;
			bodyDef.position.set(0.0f, 3.0f, 0.0f);
			bodyDef.axis.set(randomFloat(-1.0f, 1.0f), randomFloat(-1.0f, 1.0f), randomFloat(-1.0f, 1.0f));
			bodyDef.angle = M_PI * randomFloat(-1.0f, 1.0f);
			bodyDef.bodyType = eDynamicBody;
			bodyDef.angularVelocity.set(randomFloat(1.0f, 3.0f), randomFloat(1.0f, 3.0f), randomFloat(1.0f, 3.0f));
			bodyDef.angularVelocity *= sign(randomFloat(-1.0f, 1.0f));
			bodyDef.linearVelocity.set(randomFloat(1.0f, 3.0f), randomFloat(1.0f, 3.0f), randomFloat(1.0f, 3.0f));
			bodyDef.linearVelocity *= sign(randomFloat(-1.0f, 1.0f));
			Body* body = scene.createBody(bodyDef);

			BoxDef boxDef;
			boxDef.setExtents(0.5f, 0.5f, 0.5f);
			body->addBox(boxDef);
		}

		clock.Stop();

		// render current state
		glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
		scene.render(renderer);

		renderer->flush();
	}
}
