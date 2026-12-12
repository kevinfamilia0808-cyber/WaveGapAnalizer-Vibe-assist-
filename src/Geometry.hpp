#pragma once
// Pure math, no Geometry Dash / Geode dependency (so it can be unit-tested anywhere).
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace wg {

struct Vec2 { float x = 0.f, y = 0.f; };

struct Interval {
    float lo = 0.f, hi = 0.f;
    float size() const { return hi - lo; }
};

// Convex 4-corner collision shape (axis-aligned rect or rotated OBB).
struct Quad {
    std::array<Vec2, 4> p{};
    float minX = 0, maxX = 0, minY = 0, maxY = 0;
};

// Orders corners counter-clockwise and fills the bounds.
inline void finalizeQuad(Quad& q) {
    Vec2 c{0.f, 0.f};
    for (auto const& v : q.p) { c.x += v.x; c.y += v.y; }
    c.x *= 0.25f; c.y *= 0.25f;
    std::sort(q.p.begin(), q.p.end(), [&](Vec2 const& a, Vec2 const& b) {
        return std::atan2(a.y - c.y, a.x - c.x) < std::atan2(b.y - c.y, b.x - c.x);
    });
    q.minX = q.maxX = q.p[0].x;
    q.minY = q.maxY = q.p[0].y;
    for (auto const& v : q.p) {
        q.minX = std::min(q.minX, v.x); q.maxX = std::max(q.maxX, v.x);
        q.minY = std::min(q.minY, v.y); q.maxY = std::max(q.maxY, v.y);
    }
}

inline Quad quadFromRect(float x, float y, float w, float h) {
    Quad q;
    q.p = {Vec2{x, y}, Vec2{x + w, y}, Vec2{x + w, y + h}, Vec2{x, y + h}};
    finalizeQuad(q);
    return q;
}

// Y-range of (convex polygon  INTERSECT  vertical slab [xlo, xhi]).
// Returns false if the polygon does not touch the slab.
// For a convex polygon this is exactly the vertical extent of the polygon
// Minkowski-summed with an axis-aligned box of half-width (xhi-xlo)/2, before
// the vertical padding is added. That is what makes the wave-hitbox expansion exact.
inline bool slabYRange(Quad const& q, float xlo, float xhi, float& ymin, float& ymax) {
    if (q.maxX < xlo || q.minX > xhi) return false;
    Vec2 buf[16];
    int n = 4;
    for (int i = 0; i < 4; ++i) buf[i] = q.p[i];

    auto clip = [&](bool keepGreater, float xv) {
        Vec2 out[16];
        int m = 0;
        for (int i = 0; i < n; ++i) {
            Vec2 a = buf[i], b = buf[(i + 1) % n];
            bool ain = keepGreater ? a.x >= xv : a.x <= xv;
            bool bin = keepGreater ? b.x >= xv : b.x <= xv;
            if (ain) out[m++] = a;
            if (ain != bin) {
                float t = (xv - a.x) / (b.x - a.x);
                out[m++] = Vec2{xv, a.y + t * (b.y - a.y)};
            }
        }
        for (int i = 0; i < m; ++i) buf[i] = out[i];
        n = m;
    };
    clip(true, xlo);
    if (n == 0) return false;
    clip(false, xhi);
    if (n == 0) return false;

    ymin = ymax = buf[0].y;
    for (int i = 1; i < n; ++i) { ymin = std::min(ymin, buf[i].y); ymax = std::max(ymax, buf[i].y); }
    return true;
}

} // namespace wg
