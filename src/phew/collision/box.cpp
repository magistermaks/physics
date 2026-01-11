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

#include "box.hpp"
#include "../math/vec3.hpp"

namespace phew {

	/*
	 * class BoxDef
	 */

	void Box::setUserdata(void* data) const {
		userData = data;
	}

	void* Box::getUserdata() const {
		return userData;
	}

	BoxDef& BoxDef::setTransform(const Transform& transform) {
		m_transform = transform;
		return *this;
	}

	BoxDef& BoxDef::setExtents(const Vec3& extents) {
		m_extents = extents * 0.5f;
		return *this;
	}

	BoxDef& BoxDef::setExtents(float x, float y, float z) {
		return setExtents(Vec3 {x, y, z});
	}

	BoxDef& BoxDef::setRestitution(f32 restitution) {
		m_restitution = restitution;
		return *this;
	}

	BoxDef& BoxDef::setFriction(f32 friction) {
		m_friction = friction;
		return *this;
	}

	BoxDef& BoxDef::setDensity(f32 density) {
		m_density = density;
		return *this;
	}

	BoxDef& BoxDef::setSensor(bool sensor) {
		m_sensor = sensor;
		return *this;
	}

	/*
	 * class Box
	 */

	bool Box::testPoint(const Transform& tx, const Vec3& p) const {
		Transform world = mul(tx, local);
		Vec3 p0 = mult(world, p);

		for (int i = 0; i < 3; ++i) {
			f32 d = p0[i];
			f32 ei = e[i];

			if (d > ei || d < -ei) {
				return false;
			}
		}

		return true;
	}

	bool Box::raycast(const Transform& tx, RaycastData* raycast) const {
		Transform world = mul(tx, local);
		Vec3 d = mult(world.rotation, raycast->dir);
		Vec3 p = mult(world, raycast->start);
		constexpr f32 epsilon = 1.0e-8;
		f32 tmin = 0;
		f32 tmax = raycast->t;

		// t = (e[ i ] - p.[ i ]) / d[ i ]
		f32 t0;
		f32 t1;
		Vec3 n0;

		for (int i = 0; i < 3; ++i) {
			// Check for ray parallel to and outside of AABB
			if (absolute(d[i]) < epsilon) {
				// Detect separating axes
				if (p[i] < -e[i] || p[i] > e[i]) {
					return false;
				}
			}

			else {
				f32 d0 = 1.0f / d[i];
				f32 s = sign(d[i]);
				f32 ei = e[i] * s;
				Vec3 n(0, 0, 0);
				n[i] = -s;

				t0 = -(ei + p[i]) * d0;
				t1 = (ei - p[i]) * d0;

				if (t0 > tmin) {
					n0 = n;
					tmin = t0;
				}

				tmax = min(tmax, t1);

				if (tmin > tmax) {
					return false;
				}
			}
		}

		raycast->normal = mul(world.rotation, n0);
		raycast->toi = tmin;

		return true;
	}

	void Box::computeAABB(const Transform& tx, AABB* aabb) const {
		Transform world = mul(tx, local);

		Vec3 v[8] = {
			Vec3(-e.x, -e.y, -e.z),
			Vec3(-e.x, -e.y, e.z),
			Vec3(-e.x, e.y, -e.z),
			Vec3(-e.x, e.y, e.z),
			Vec3(e.x, -e.y, -e.z),
			Vec3(e.x, -e.y, e.z),
			Vec3(e.x, e.y, -e.z),
			Vec3(e.x, e.y, e.z)};

		for (i32 i = 0; i < 8; ++i) {
			v[i] = mul(world, v[i]);
		}

		Vec3 min_vec (PHEW_F32_MAX, PHEW_F32_MAX, PHEW_F32_MAX);
		Vec3 max_vec (-PHEW_F32_MAX, -PHEW_F32_MAX, -PHEW_F32_MAX);

		for (i32 i = 0; i < 8; ++i) {
			min_vec = min(min_vec, v[i]);
			max_vec = max(max_vec, v[i]);
		}

		aabb->min = min_vec;
		aabb->max = max_vec;
	}

	void Box::computeMass(MassData* md) const {
		constexpr f32 one12th = (1.0f / 12.0f);

		// Calculate inertia tensor
		f32 ex2 = 4.0f * e.x * e.x;
		f32 ey2 = 4.0f * e.y * e.y;
		f32 ez2 = 4.0f * e.z * e.z;
		f32 mass = 8.0f * e.x * e.y * e.z * density;
		f32 x = one12th * mass * (ey2 + ez2);
		f32 y = one12th * mass * (ex2 + ez2);
		f32 z = one12th * mass * (ex2 + ey2);
		Mat3 I = diagonal(x, y, z);

		// Transform tensor to local space
		I = local.rotation * I * transpose(local.rotation);
		Mat3 mi;
		loadIdentity(mi);
		I += (mi * dot(local.position, local.position) - outerProduct(local.position, local.position)) * mass;

		md->center = local.position;
		md->inertia = I;
		md->mass = mass;
	}

	//--------------------------------------------------------------------------------------------------
	const i32 kBoxIndices[36] = {
		1 - 1, 7 - 1, 5 - 1,
		1 - 1, 3 - 1, 7 - 1,
		1 - 1, 4 - 1, 3 - 1,
		1 - 1, 2 - 1, 4 - 1,
		3 - 1, 8 - 1, 7 - 1,
		3 - 1, 4 - 1, 8 - 1,
		5 - 1, 7 - 1, 8 - 1,
		5 - 1, 8 - 1, 6 - 1,
		1 - 1, 5 - 1, 6 - 1,
		1 - 1, 6 - 1, 2 - 1,
		2 - 1, 6 - 1, 8 - 1,
		2 - 1, 8 - 1, 4 - 1
	};

	void Box::render(const Transform& tx, bool awake, Render* render) const {
		Transform world = mul(tx, local);

		Vec3 vertices[8] = {
			Vec3(-e.x, -e.y, -e.z),
			Vec3(-e.x, -e.y, e.z),
			Vec3(-e.x, e.y, -e.z),
			Vec3(-e.x, e.y, e.z),
			Vec3(e.x, -e.y, -e.z),
			Vec3(e.x, -e.y, e.z),
			Vec3(e.x, e.y, -e.z),
			Vec3(e.x, e.y, e.z)};

		if (awake) {
			render->setColor(0.3f, 0.3f, 0.9f);
		} else {
			render->setColor(0.9f, 0.3f, 0.3f);
		}

		for (i32 i = 0; i < 36; i += 3) {
			Vec3 a = mul(world, vertices[kBoxIndices[i]]);
			Vec3 b = mul(world, vertices[kBoxIndices[i + 1]]);
			Vec3 c = mul(world, vertices[kBoxIndices[i + 2]]);

			Vec3 n = normalize(cross(b - a, c - a));

			// draw wireframe
			// render->setColor(0.2f, 0.4f, 0.7f);
			// render->setPosition(a.x, a.y, a.z);
			// render->drawLine(b.x, b.y, b.z);
			// render->drawLine(c.x, c.y, c.z);
			// render->drawLine(a.x, a.y, a.z);

			render->setNormal(n.x, n.y, n.z);
			render->drawTriangle(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z);
		}
	}

}