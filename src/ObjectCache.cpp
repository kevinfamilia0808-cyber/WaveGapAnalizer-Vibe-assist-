#include "ObjectCache.hpp"

using namespace geode::prelude;

namespace wg {

// Collision shape the game itself uses:
//  - not rotated (multiples of 90 deg): the object rect  (GameObject::getObjectRect)
//  - rotated: the oriented box corners (GameObject::getOrientedBox -> OBB2D::m_corners)
// NOTE: slopes are triangles in-game; here they are the full rect/OBB (see README).
static bool computeQuad(GameObject* o, Quad& q) {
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
    if (!objects) return;
    CCObject* it = nullptr;
    CCARRAY_FOREACH(objects, it) {
        auto* o = static_cast<GameObject*>(it);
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
