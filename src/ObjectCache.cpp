#include "ObjectCache.hpp"

using namespace geode::prelude;

namespace wg {

// Slopes are RIGHT TRIANGLES that fill the object box, not squares.
// Built from public data only (iOS has no address for getSlopeAngle/slopeYPos):
//   base shape (no flip, no rotation) = right angle at bottom-right, hypotenuse rising to the right.
//   then flipX / flipY, then rotation (clockwise, as cocos2d does).
// ASSUMPTION: that base orientation. It is cross-checked against the game's own
// m_slopeUphill flag; the agreement count is logged at level load.
static int g_slopeAgree = 0, g_slopeDisagree = 0;

static bool computeSlopeTriangle(GameObject* o, Quad& q) {
    float rotDeg = o->getObjectRotation();
    float th = rotDeg * 3.14159265f / 180.f;
    float ux = std::cos(th), uy = -std::sin(th); // local +x axis in world
    float vx = std::sin(th), vy = std::cos(th);  // local +y axis in world
    float r90 = std::fmod(std::fabs(rotDeg), 90.f);
    bool aligned = r90 < 0.01f || r90 > 89.99f;

    float cx, cy, a, b;
    if (aligned) {
        auto const& rc = o->getObjectRect();
        if (rc.size.width <= 0.f || rc.size.height <= 0.f) return false;
        cx = rc.origin.x + rc.size.width * 0.5f;
        cy = rc.origin.y + rc.size.height * 0.5f;
        float m = std::fmod(std::fabs(rotDeg), 180.f);
        bool swapped = m > 45.f && m < 135.f; // rect is already rotated by 90/270
        a = (swapped ? rc.size.height : rc.size.width) * 0.5f;
        b = (swapped ? rc.size.width : rc.size.height) * 0.5f;
    } else {
        if (o->m_isOrientedBoxDirty) o->updateOrientedBox();
        auto* obb = o->getOrientedBox();
        if (!obb) return false;
        cx = cy = 0.f;
        for (int i = 0; i < 4; ++i) { cx += obb->m_corners[i].x; cy += obb->m_corners[i].y; }
        cx *= 0.25f; cy *= 0.25f;
        a = b = 0.f;
        for (int i = 0; i < 4; ++i) {
            float dx = obb->m_corners[i].x - cx, dy = obb->m_corners[i].y - cy;
            a = std::max(a, std::fabs(dx * ux + dy * uy));
            b = std::max(b, std::fabs(dx * vx + dy * vy));
        }
    }
    float sx = o->m_isFlipX ? -1.f : 1.f, sy = o->m_isFlipY ? -1.f : 1.f;
    // local corners: BL, BR, TR (the triangle) + centre (lies on the hypotenuse; keeps a 4-point shape)
    float lx[4] = {-a * sx, a * sx, a * sx, 0.f};
    float ly[4] = {-b * sy, -b * sy, b * sy, 0.f};
    for (int i = 0; i < 4; ++i)
        q.p[i] = Vec2{cx + lx[i] * ux + ly[i] * vx, cy + lx[i] * uy + ly[i] * vy};
    finalizeQuad(q);

    // validation data: does my hypotenuse direction match the game's slope flag?
    float dxw = (lx[2] - lx[0]) * ux + (ly[2] - ly[0]) * vx;
    float dyw = (lx[2] - lx[0]) * uy + (ly[2] - ly[0]) * vy;
    bool risesRight = dxw * dyw > 0.f;
    if (risesRight == o->m_slopeUphill) ++g_slopeAgree; else ++g_slopeDisagree;
    return true;
}

// Collision shape of one object:
//  - slope: right triangle (above)
//  - not rotated (multiples of 90 deg): the object rect  (GameObject::getObjectRect)
//  - rotated: the oriented box corners (GameObject::getOrientedBox -> OBB2D::m_corners)
static bool computeQuad(GameObject* o, Quad& q) {
    if (o->m_objectType == GameObjectType::Slope) return computeSlopeTriangle(o, q);
    float rot = o->getObjectRotation();
    float r = std::fmod(std::fabs(rot), 90.f);
    bool aligned = r < 0.01f || r > 89.99f;
    if (aligned) {
        auto const& rc = o->getObjectRect();
        if (rc.size.width <= 0.f || rc.size.height <= 0.f) return false;
        q = quadFromRect(rc.origin.x, rc.origin.y, rc.size.width, rc.size.height);
        return true;
    }
    if (o->m_isOrientedBoxDirty) o->updateOrientedBox();
    auto* obb = o->getOrientedBox();
    if (!obb) return false;
    for (int i = 0; i < 4; ++i) q.p[i] = Vec2{obb->m_corners[i].x, obb->m_corners[i].y};
    finalizeQuad(q);
    return true;
}

void ObjectCache::clear() {
    m_recs.clear();
    m_buckets.clear();
    m_dynamic.clear();
    m_stamp.clear();
    m_stampId = 0;
}

void ObjectCache::addToBuckets(int idx) {
    Quad const& q = m_recs[idx].quad;
    int a = (int)std::floor(q.minX / kBucket), b = (int)std::floor(q.maxX / kBucket);
    for (int k = a; k <= b; ++k) m_buckets[k].push_back(idx);
}

void ObjectCache::build(CCArray* objects) {
    clear();
    g_slopeAgree = g_slopeDisagree = 0;
    if (!objects) return;
    for (auto* o : CCArrayExt<GameObject*>(objects)) {
        if (!o) continue;
        auto t = o->m_objectType;
        if (t != GameObjectType::Solid && t != GameObjectType::Hazard && t != GameObjectType::Slope) continue;
        Rec r;
        r.obj = o;
        r.valid = computeQuad(o, r.quad);
        auto const& rc = o->getObjectRect();
        r.ox = rc.origin.x; r.oy = rc.origin.y; r.w = rc.size.width; r.h = rc.size.height;
        r.rot = o->getObjectRotation();
        m_recs.push_back(r);
        if (r.valid) addToBuckets((int)m_recs.size() - 1);
    }
    m_stamp.assign(m_recs.size(), 0);
    log::info("[WaveGap] cached {} objects; slope triangles agreeing with m_slopeUphill: {} agree / {} disagree",
        m_recs.size(), g_slopeAgree, g_slopeDisagree);
}

bool ObjectCache::refresh(Rec& r) {
    auto const& rc = r.obj->getObjectRect();
    float rot = r.obj->getObjectRotation();
    if (rc.origin.x == r.ox && rc.origin.y == r.oy && rc.size.width == r.w && rc.size.height == r.h && rot == r.rot)
        return false;
    r.ox = rc.origin.x; r.oy = rc.origin.y; r.w = rc.size.width; r.h = rc.size.height; r.rot = rot;
    r.valid = computeQuad(r.obj, r.quad);
    return true;
}

void ObjectCache::query(float xmin, float xmax, std::vector<Quad const*>& out) {
    out.clear();
    if (m_recs.empty()) return;
    ++m_stampId;
    auto consider = [&](int idx, bool checkMoved) {
        if (m_stamp[idx] == m_stampId) return;
        m_stamp[idx] = m_stampId;
        Rec& r = m_recs[idx];
        if (checkMoved && refresh(r) && !r.dynamic) { r.dynamic = true; m_dynamic.push_back(idx); }
        if (!r.valid) return;
        if (r.obj->m_isGroupDisabled) return; // switched off by a group toggle
        if (r.quad.maxX < xmin || r.quad.minX > xmax) return;
        out.push_back(&r.quad);
    };
    int a = (int)std::floor(xmin / kBucket), b = (int)std::floor(xmax / kBucket);
    for (int k = a; k <= b; ++k) {
        auto it = m_buckets.find(k);
        if (it == m_buckets.end()) continue;
        for (int idx : it->second) consider(idx, true);
    }
    // known movers can be anywhere now; always consider them
    for (int idx : m_dynamic) {
        consider(idx, true); // stamp check inside prevents duplicates
    }
}

void ObjectCache::sweepForMovers() {
    for (size_t i = 0; i < m_recs.size(); ++i) {
        Rec& r = m_recs[i];
        if (refresh(r) && !r.dynamic) { r.dynamic = true; m_dynamic.push_back((int)i); }
    }
}

} // namespace wg
