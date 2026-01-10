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

#include "q3Box.hpp"
#include "../math/q3Vec3.hpp"

bool q3Box::testPoint(const q3Transform& tx, const q3Vec3& p) const {
	q3Transform world = q3Mul(tx, local);
	q3Vec3 p0 = q3MulT(world, p);

	for (int i = 0; i < 3; ++i) {
		f32 d = p0[i];
		f32 ei = e[i];

		if (d > ei || d < -ei) {
			return false;
		}
	}

	return true;
}

bool q3Box::raycast(const q3Transform& tx, q3RaycastData* raycast) const {
	q3Transform world = q3Mul(tx, local);
	q3Vec3 d = q3MulT(world.rotation, raycast->dir);
	q3Vec3 p = q3MulT(world, raycast->start);
	constexpr f32 epsilon = 1.0e-8;
	f32 tmin = 0;
	f32 tmax = raycast->t;

	// t = (e[ i ] - p.[ i ]) / d[ i ]
	f32 t0;
	f32 t1;
	q3Vec3 n0;

	for (int i = 0; i < 3; ++i) {
		// Check for ray parallel to and outside of AABB
		if (q3Abs(d[i]) < epsilon) {
			// Detect separating axes
			if (p[i] < -e[i] || p[i] > e[i]) {
				return false;
			}
		}

		else {
			f32 d0 = 1.0f / d[i];
			f32 s = q3Sign(d[i]);
			f32 ei = e[i] * s;
			q3Vec3 n(0, 0, 0);
			n[i] = -s;

			t0 = -(ei + p[i]) * d0;
			t1 = (ei - p[i]) * d0;

			if (t0 > tmin) {
				n0 = n;
				tmin = t0;
			}

			tmax = q3Min(tmax, t1);

			if (tmin > tmax) {
				return false;
			}
		}
	}

	raycast->normal = q3Mul(world.rotation, n0);
	raycast->toi = tmin;

	return true;
}

void q3Box::computeAABB(const q3Transform& tx, q3AABB* aabb) const {
	q3Transform world = q3Mul(tx, local);

	q3Vec3 v[8] = {
		q3Vec3(-e.x, -e.y, -e.z),
		q3Vec3(-e.x, -e.y, e.z),
		q3Vec3(-e.x, e.y, -e.z),
		q3Vec3(-e.x, e.y, e.z),
		q3Vec3(e.x, -e.y, -e.z),
		q3Vec3(e.x, -e.y, e.z),
		q3Vec3(e.x, e.y, -e.z),
		q3Vec3(e.x, e.y, e.z)};

	for (i32 i = 0; i < 8; ++i) {
		v[i] = q3Mul(world, v[i]);
	}

	q3Vec3 min(Q3_R32_MAX, Q3_R32_MAX, Q3_R32_MAX);
	q3Vec3 max(-Q3_R32_MAX, -Q3_R32_MAX, -Q3_R32_MAX);

	for (i32 i = 0; i < 8; ++i) {
		min = q3Min(min, v[i]);
		max = q3Max(max, v[i]);
	}

	aabb->min = min;
	aabb->max = max;
}

void q3Box::computeMass(q3MassData* md) const {
	constexpr f32 one12th = (1.0f / 12.0f);

	// Calculate inertia tensor
	f32 ex2 = 4.0f * e.x * e.x;
	f32 ey2 = 4.0f * e.y * e.y;
	f32 ez2 = 4.0f * e.z * e.z;
	f32 mass = 8.0f * e.x * e.y * e.z * density;
	f32 x = one12th * mass * (ey2 + ez2);
	f32 y = one12th * mass * (ex2 + ez2);
	f32 z = one12th * mass * (ex2 + ey2);
	q3Mat3 I = q3Diagonal(x, y, z);

	// Transform tensor to local space
	I = local.rotation * I * q3Transpose(local.rotation);
	q3Mat3 identity;
	q3Identity(identity);
	I += (identity * q3Dot(local.position, local.position) - q3OuterProduct(local.position, local.position)) * mass;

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

void q3Box::render(const q3Transform& tx, bool awake, q3Render* render) const {
	q3Transform world = q3Mul(tx, local);

	q3Vec3 vertices[8] = {
		q3Vec3(-e.x, -e.y, -e.z),
		q3Vec3(-e.x, -e.y, e.z),
		q3Vec3(-e.x, e.y, -e.z),
		q3Vec3(-e.x, e.y, e.z),
		q3Vec3(e.x, -e.y, -e.z),
		q3Vec3(e.x, -e.y, e.z),
		q3Vec3(e.x, e.y, -e.z),
		q3Vec3(e.x, e.y, e.z)};

	for (i32 i = 0; i < 36; i += 3) {
		q3Vec3 a = q3Mul(world, vertices[kBoxIndices[i]]);
		q3Vec3 b = q3Mul(world, vertices[kBoxIndices[i + 1]]);
		q3Vec3 c = q3Mul(world, vertices[kBoxIndices[i + 2]]);

		q3Vec3 n = q3Normalize(q3Cross(b - a, c - a));

		// render->SetPenColor( 0.2f, 0.4f, 0.7f, 0.5f );
		// render->SetPenPosition( a.x, a.y, a.z );
		// render->Line( b.x, b.y, b.z );
		// render->Line( c.x, c.y, c.z );
		// render->Line( a.x, a.y, a.z );

		render->SetTriNormal(n.x, n.y, n.z);
		render->Triangle(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z);
	}
}
