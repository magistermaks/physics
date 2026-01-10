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

#include "collide.hpp"
#include "../dynamics/body.hpp"
#include "../dynamics/contact.hpp"

namespace phew {

	static bool trackFaceAxis(i32* axis, i32 n, f32 s, f32* sMax, const Vec3& normal, Vec3* axisNormal) {
		if (s > 0.0f) {
			return true;
		}

		if (s > *sMax) {
			*sMax = s;
			*axis = n;
			*axisNormal = normal;
		}

		return false;
	}

	static bool trackEdgeAxis(i32* axis, i32 n, f32 s, f32* sMax, const Vec3& normal, Vec3* axisNormal) {
		if (s > 0.0f) {
			return true;
		}

		f32 l = 1.0f / length(normal);
		s *= l;

		if (s > *sMax) {
			*sMax = s;
			*axis = n;
			*axisNormal = normal * l;
		}

		return false;
	}

	struct ClipVertex {
		ClipVertex() {
			f.key = ~0;
		}

		Vec3 v;
		FeaturePair f;
	};

	static void computeReferenceEdgesAndBasis(const Vec3& eR, const Transform& rtx, Vec3 n, i32 axis, u8* out, Mat3* basis, Vec3* e) {
		n = mult(rtx.rotation, n);

		if (axis >= 3)
			axis -= 3;

		switch (axis) {
			case 0:
				if (n.x > 0.0f) {
					out[0] = 1;
					out[1] = 8;
					out[2] = 7;
					out[3] = 9;

					e->set(eR.y, eR.z, eR.x);
					basis->setRows(rtx.rotation.ey, rtx.rotation.ez, rtx.rotation.ex);
				}

				else {
					out[0] = 11;
					out[1] = 3;
					out[2] = 10;
					out[3] = 5;

					e->set(eR.z, eR.y, eR.x);
					basis->setRows(rtx.rotation.ez, rtx.rotation.ey, -rtx.rotation.ex);
				}
				break;

			case 1:
				if (n.y > 0.0f) {
					out[0] = 0;
					out[1] = 1;
					out[2] = 2;
					out[3] = 3;

					e->set(eR.z, eR.x, eR.y);
					basis->setRows(rtx.rotation.ez, rtx.rotation.ex, rtx.rotation.ey);
				}

				else {
					out[0] = 4;
					out[1] = 5;
					out[2] = 6;
					out[3] = 7;

					e->set(eR.z, eR.x, eR.y);
					basis->setRows(rtx.rotation.ez, -rtx.rotation.ex, -rtx.rotation.ey);
				}
				break;

			case 2:
				if (n.z > 0.0f) {
					out[0] = 11;
					out[1] = 4;
					out[2] = 8;
					out[3] = 0;

					e->set(eR.y, eR.x, eR.z);
					basis->setRows(-rtx.rotation.ey, rtx.rotation.ex, rtx.rotation.ez);
				}

				else {
					out[0] = 6;
					out[1] = 10;
					out[2] = 2;
					out[3] = 9;

					e->set(eR.y, eR.x, eR.z);
					basis->setRows(-rtx.rotation.ey, -rtx.rotation.ex, -rtx.rotation.ez);
				}
				break;
		}
	}

	static void computeIncidentFace(const Transform& itx, const Vec3& e, Vec3 n, ClipVertex* out) {
		n = -mult(itx.rotation, n);
		Vec3 absN = absolute(n);

		if (absN.x > absN.y && absN.x > absN.z) {
			if (n.x > 0.0f) {
				out[0].v.set(e.x, e.y, -e.z);
				out[1].v.set(e.x, e.y, e.z);
				out[2].v.set(e.x, -e.y, e.z);
				out[3].v.set(e.x, -e.y, -e.z);

				out[0].f.inI = 9;
				out[0].f.outI = 1;
				out[1].f.inI = 1;
				out[1].f.outI = 8;
				out[2].f.inI = 8;
				out[2].f.outI = 7;
				out[3].f.inI = 7;
				out[3].f.outI = 9;
			}

			else {
				out[0].v.set(-e.x, -e.y, e.z);
				out[1].v.set(-e.x, e.y, e.z);
				out[2].v.set(-e.x, e.y, -e.z);
				out[3].v.set(-e.x, -e.y, -e.z);

				out[0].f.inI = 5;
				out[0].f.outI = 11;
				out[1].f.inI = 11;
				out[1].f.outI = 3;
				out[2].f.inI = 3;
				out[2].f.outI = 10;
				out[3].f.inI = 10;
				out[3].f.outI = 5;
			}
		}

		else if (absN.y > absN.x && absN.y > absN.z) {
			if (n.y > 0.0f) {
				out[0].v.set(-e.x, e.y, e.z);
				out[1].v.set(e.x, e.y, e.z);
				out[2].v.set(e.x, e.y, -e.z);
				out[3].v.set(-e.x, e.y, -e.z);

				out[0].f.inI = 3;
				out[0].f.outI = 0;
				out[1].f.inI = 0;
				out[1].f.outI = 1;
				out[2].f.inI = 1;
				out[2].f.outI = 2;
				out[3].f.inI = 2;
				out[3].f.outI = 3;
			}

			else {
				out[0].v.set(e.x, -e.y, e.z);
				out[1].v.set(-e.x, -e.y, e.z);
				out[2].v.set(-e.x, -e.y, -e.z);
				out[3].v.set(e.x, -e.y, -e.z);

				out[0].f.inI = 7;
				out[0].f.outI = 4;
				out[1].f.inI = 4;
				out[1].f.outI = 5;
				out[2].f.inI = 5;
				out[2].f.outI = 6;
				out[3].f.inI = 5;
				out[3].f.outI = 6;
			}
		}

		else {
			if (n.z > 0.0f) {
				out[0].v.set(-e.x, e.y, e.z);
				out[1].v.set(-e.x, -e.y, e.z);
				out[2].v.set(e.x, -e.y, e.z);
				out[3].v.set(e.x, e.y, e.z);

				out[0].f.inI = 0;
				out[0].f.outI = 11;
				out[1].f.inI = 11;
				out[1].f.outI = 4;
				out[2].f.inI = 4;
				out[2].f.outI = 8;
				out[3].f.inI = 8;
				out[3].f.outI = 0;
			}

			else {
				out[0].v.set(e.x, -e.y, -e.z);
				out[1].v.set(-e.x, -e.y, -e.z);
				out[2].v.set(-e.x, e.y, -e.z);
				out[3].v.set(e.x, e.y, -e.z);

				out[0].f.inI = 9;
				out[0].f.outI = 6;
				out[1].f.inI = 6;
				out[1].f.outI = 10;
				out[2].f.inI = 10;
				out[2].f.outI = 2;
				out[3].f.inI = 2;
				out[3].f.outI = 9;
			}
		}

		for (i32 i = 0; i < 4; ++i) {
			out[i].v = mul(itx, out[i].v);
		}
	}

	static i32 orthographic(f32 sign, f32 e, i32 axis, i32 clipEdge, ClipVertex* in, i32 inCount, ClipVertex* out) {
		i32 outCount = 0;
		ClipVertex a = in[inCount - 1];

		for (i32 i = 0; i < inCount; ++i) {
			ClipVertex b = in[i];

			f32 da = sign * a.v[axis] - e;
			f32 db = sign * b.v[axis] - e;

			ClipVertex cv;

#define IsInFront(a) ((a) < 0.0f)
#define IsBehind(a) ((a) >= 0.0f)
#define IsOn(a) ((a) < 0.005f && (a) > -0.005f)

			// B
			if (((IsInFront(da) && IsInFront(db)) || IsOn(da) || IsOn(db))) {
				assert(outCount < 8);
				out[outCount++] = b;
			}

			// I
			else if (IsInFront(da) && IsBehind(db)) {
				cv.f = b.f;
				cv.v = a.v + (b.v - a.v) * (da / (da - db));
				cv.f.outR = clipEdge;
				cv.f.outI = 0;
				assert(outCount < 8);
				out[outCount++] = cv;
			}

			// I, B
			else if (IsBehind(da) && IsInFront(db)) {
				cv.f = a.f;
				cv.v = a.v + (b.v - a.v) * (da / (da - db));
				cv.f.inR = clipEdge;
				cv.f.inI = 0;
				assert(outCount < 8);
				out[outCount++] = cv;

				assert(outCount < 8);
				out[outCount++] = b;
			}

#undef IsInFront
#undef IsBehind
#undef IsOn

			a = b;
		}

		return outCount;
	}

	// Resources (also see boxToBox's resources):
	// http://www.randygaul.net/2013/10/27/sutherland-hodgman-clipping/
	static i32 clip(const Vec3& rPos, const Vec3& e, u8* clipEdges, const Mat3& basis, ClipVertex* incident, ClipVertex* outVerts, f32* outDepths) {
		i32 inCount = 4;
		i32 outCount;
		ClipVertex in[8];
		ClipVertex out[8];

		for (i32 i = 0; i < 4; ++i)
			in[i].v = mult(basis, incident[i].v - rPos);

		outCount = orthographic(1.0f, e.x, 0, clipEdges[0], in, inCount, out);

		if (!outCount)
			return 0;

		inCount = orthographic(1.0, e.y, 1, clipEdges[1], out, outCount, in);

		if (!inCount)
			return 0;

		outCount = orthographic(-1.0, e.x, 0, clipEdges[2], in, inCount, out);

		if (!outCount)
			return 0;

		inCount = orthographic(-1.0, e.y, 1, clipEdges[3], out, outCount, in);

		// Keep incident vertices behind the reference face
		outCount = 0;
		for (i32 i = 0; i < inCount; ++i) {
			f32 d = in[i].v.z - e.z;

			if (d <= 0.0f) {
				outVerts[outCount].v = mul(basis, in[i].v) + rPos;
				outVerts[outCount].f = in[i].f;
				outDepths[outCount++] = d;
			}
		}

		assert(outCount <= 8);

		return outCount;
	}

	static void edgesContact(Vec3* CA, Vec3* CB, const Vec3& PA, const Vec3& QA, const Vec3& PB, const Vec3& QB) {
		Vec3 DA = QA - PA;
		Vec3 DB = QB - PB;
		Vec3 r = PA - PB;
		f32 a = dot(DA, DA);
		f32 e = dot(DB, DB);
		f32 f = dot(DB, r);
		f32 c = dot(DA, r);

		f32 b = dot(DA, DB);
		f32 denom = a * e - b * b;

		f32 TA = (b * f - c * e) / denom;
		f32 TB = (b * TA + f) / e;

		*CA = PA + DA * TA;
		*CB = PB + DB * TB;
	}

	static void supportEdge(const Transform& tx, const Vec3& e, Vec3 n, Vec3* aOut, Vec3* bOut) {
		n = mult(tx.rotation, n);
		Vec3 absN = absolute(n);
		Vec3 a, b;

		// x > y
		if (absN.x > absN.y) {
			// x > y > z
			if (absN.y > absN.z) {
				a.set(e.x, e.y, e.z);
				b.set(e.x, e.y, -e.z);
			}

			// x > z > y || z > x > y
			else {
				a.set(e.x, e.y, e.z);
				b.set(e.x, -e.y, e.z);
			}
		}

		// y > x
		else {
			// y > x > z
			if (absN.x > absN.z) {
				a.set(e.x, e.y, e.z);
				b.set(e.x, e.y, -e.z);
			}

			// z > y > x || y > z > x
			else {
				a.set(e.x, e.y, e.z);
				b.set(-e.x, e.y, e.z);
			}
		}

		f32 signx = sign(n.x);
		f32 signy = sign(n.y);
		f32 signz = sign(n.z);

		a.x *= signx;
		a.y *= signy;
		a.z *= signz;
		b.x *= signx;
		b.y *= signy;
		b.z *= signz;

		*aOut = mul(tx, a);
		*bOut = mul(tx, b);
	}

	// Resources:
	// http://www.randygaul.net/2014/05/22/deriving-obb-to-obb-intersection-sat/
	// https://box2d.googlecode.com/files/GDC2007_ErinCatto.zip
	// https://box2d.googlecode.com/files/Box2D_Lite.zip
	void boxToBox(Manifold* m, Box* a, Box* b) {
		Transform atx = a->body->getTransform();
		Transform btx = b->body->getTransform();
		Transform aL = a->local;
		Transform bL = b->local;
		atx = mul(atx, aL);
		btx = mul(btx, bL);
		Vec3 eA = a->e;
		Vec3 eB = b->e;

		// B's frame in A's space
		Mat3 C = transpose(atx.rotation) * btx.rotation;

		Mat3 absC;
		bool parallel = false;
		constexpr f32 kCosTol = 1.0e-6;

		for (i32 i = 0; i < 3; ++i) {
			for (i32 j = 0; j < 3; ++j) {
				f32 val = absolute(C[i][j]);
				absC[i][j] = val;

				if (val + kCosTol >= 1.0f)
					parallel = true;
			}
		}

		// Vector from center A to center B in A's space
		Vec3 t = mult(atx.rotation, btx.position - atx.position);

		// Query states
		f32 s;
		f32 aMax = -PHEW_F32_MAX;
		f32 bMax = -PHEW_F32_MAX;
		f32 eMax = -PHEW_F32_MAX;
		i32 aAxis = ~0;
		i32 bAxis = ~0;
		i32 eAxis = ~0;
		Vec3 nA;
		Vec3 nB;
		Vec3 nE;

		// Face axis checks

		// a's x axis
		s = absolute(t.x) - (eA.x + dot(absC.column0(), eB));
		if (trackFaceAxis(&aAxis, 0, s, &aMax, atx.rotation.ex, &nA)) return;

		// a's y axis
		s = absolute(t.y) - (eA.y + dot(absC.column1(), eB));
		if (trackFaceAxis(&aAxis, 1, s, &aMax, atx.rotation.ey, &nA)) return;

		// a's z axis
		s = absolute(t.z) - (eA.z + dot(absC.column2(), eB));
		if (trackFaceAxis(&aAxis, 2, s, &aMax, atx.rotation.ez, &nA)) return;

		// b's x axis
		s = absolute(dot(t, C.ex)) - (eB.x + dot(absC.ex, eA));
		if (trackFaceAxis(&bAxis, 3, s, &bMax, btx.rotation.ex, &nB)) return;

		// b's y axis
		s = absolute(dot(t, C.ey)) - (eB.y + dot(absC.ey, eA));
		if (trackFaceAxis(&bAxis, 4, s, &bMax, btx.rotation.ey, &nB)) return;

		// b's z axis
		s = absolute(dot(t, C.ez)) - (eB.z + dot(absC.ez, eA));
		if (trackFaceAxis(&bAxis, 5, s, &bMax, btx.rotation.ez, &nB)) return;

		if (!parallel) {

			// Edge axis checks
			f32 rA;
			f32 rB;

			// Cross( a.x, b.x )
			rA = eA.y * absC[0][2] + eA.z * absC[0][1];
			rB = eB.y * absC[2][0] + eB.z * absC[1][0];
			s = absolute(t.z * C[0][1] - t.y * C[0][2]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 6, s, &eMax, Vec3(0.0f, -C[0][2], C[0][1]), &nE)) return;

			// Cross( a.x, b.y )
			rA = eA.y * absC[1][2] + eA.z * absC[1][1];
			rB = eB.x * absC[2][0] + eB.z * absC[0][0];
			s = absolute(t.z * C[1][1] - t.y * C[1][2]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 7, s, &eMax, Vec3(0.0f, -C[1][2], C[1][1]), &nE)) return;

			// Cross( a.x, b.z )
			rA = eA.y * absC[2][2] + eA.z * absC[2][1];
			rB = eB.x * absC[1][0] + eB.y * absC[0][0];
			s = absolute(t.z * C[2][1] - t.y * C[2][2]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 8, s, &eMax, Vec3(0.0f, -C[2][2], C[2][1]), &nE)) return;

			// Cross( a.y, b.x )
			rA = eA.x * absC[0][2] + eA.z * absC[0][0];
			rB = eB.y * absC[2][1] + eB.z * absC[1][1];
			s = absolute(t.x * C[0][2] - t.z * C[0][0]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 9, s, &eMax, Vec3(C[0][2], 0.0f, -C[0][0]), &nE)) return;

			// Cross( a.y, b.y )
			rA = eA.x * absC[1][2] + eA.z * absC[1][0];
			rB = eB.x * absC[2][1] + eB.z * absC[0][1];
			s = absolute(t.x * C[1][2] - t.z * C[1][0]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 10, s, &eMax, Vec3(C[1][2], 0.0f, -C[1][0]), &nE)) return;

			// Cross( a.y, b.z )
			rA = eA.x * absC[2][2] + eA.z * absC[2][0];
			rB = eB.x * absC[1][1] + eB.y * absC[0][1];
			s = absolute(t.x * C[2][2] - t.z * C[2][0]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 11, s, &eMax, Vec3(C[2][2], 0.0f, -C[2][0]), &nE)) return;

			// Cross( a.z, b.x )
			rA = eA.x * absC[0][1] + eA.y * absC[0][0];
			rB = eB.y * absC[2][2] + eB.z * absC[1][2];
			s = absolute(t.y * C[0][0] - t.x * C[0][1]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 12, s, &eMax, Vec3(-C[0][1], C[0][0], 0.0f), &nE)) return;

			// Cross( a.z, b.y )
			rA = eA.x * absC[1][1] + eA.y * absC[1][0];
			rB = eB.x * absC[2][2] + eB.z * absC[0][2];
			s = absolute(t.y * C[1][0] - t.x * C[1][1]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 13, s, &eMax, Vec3(-C[1][1], C[1][0], 0.0f), &nE)) return;

			// Cross( a.z, b.z )
			rA = eA.x * absC[2][1] + eA.y * absC[2][0];
			rB = eB.x * absC[1][2] + eB.y * absC[0][2];
			s = absolute(t.y * C[2][0] - t.x * C[2][1]) - (rA + rB);
			if (trackEdgeAxis(&eAxis, 14, s, &eMax, Vec3(-C[2][1], C[2][0], 0.0f), &nE)) return;
		}

		// Artificial axis bias to improve frame coherence
		constexpr f32 kRelTol = 0.95f;
		constexpr f32 kAbsTol = 0.01f;

		i32 axis;
		f32 sMax;
		Vec3 n;
		f32 faceMax = max(aMax, bMax);

		if (kRelTol * eMax > faceMax + kAbsTol) {
			axis = eAxis;
			sMax = eMax;
			n = nE;
		}

		else {
			if (kRelTol * bMax > aMax + kAbsTol) {
				axis = bAxis;
				sMax = bMax;
				n = nB;
			}

			else {
				axis = aAxis;
				sMax = aMax;
				n = nA;
			}
		}

		if (dot(n, btx.position - atx.position) < 0.0f) {
			n = -n;
		}

		if (axis == ~0) {
			return;
		}

		if (axis < 6) {
			Transform rtx;
			Transform itx;
			Vec3 eR;
			Vec3 eI;
			bool flip;

			if (axis < 3) {
				rtx = atx;
				itx = btx;
				eR = eA;
				eI = eB;
				flip = false;
			}

			else {
				rtx = btx;
				itx = atx;
				eR = eB;
				eI = eA;
				flip = true;
				n = -n;
			}

			// Compute reference and incident edge information necessary for clipping
			ClipVertex incident[4];
			computeIncidentFace(itx, eI, n, incident);
			u8 clipEdges[4];
			Mat3 basis;
			Vec3 e;
			computeReferenceEdgesAndBasis(eR, rtx, n, axis, clipEdges, &basis, &e);

			// Clip the incident face against the reference face side planes
			ClipVertex out[8];
			f32 depths[8];
			i32 outNum;
			outNum = clip(rtx.position, e, clipEdges, basis, incident, out, depths);

			if (outNum) {
				m->contactCount = outNum;
				m->normal = flip ? -n : n;

				for (i32 i = 0; i < outNum; ++i) {
					Contact* c = m->contacts + i;

					FeaturePair pair = out[i].f;

					if (flip) {
						std::swap(pair.inI, pair.inR);
						std::swap(pair.outI, pair.outR);
					}

					c->fp = out[i].f;
					c->position = out[i].v;
					c->penetration = depths[i];
				}
			}
		}

		else {
			n = atx.rotation * n;

			if (dot(n, btx.position - atx.position) < 0.0f) {
				n = -n;
			}

			Vec3 PA, QA;
			Vec3 PB, QB;
			supportEdge(atx, eA, n, &PA, &QA);
			supportEdge(btx, eB, -n, &PB, &QB);

			Vec3 CA, CB;
			edgesContact(&CA, &CB, PA, QA, PB, QB);

			m->normal = n;
			m->contactCount = 1;

			Contact* c = m->contacts;
			FeaturePair pair;
			pair.key = axis;
			c->fp = pair;
			c->penetration = sMax;
			c->position = (CA + CB) * 0.5f;
		}
	}

}