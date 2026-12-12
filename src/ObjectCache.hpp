#pragma once
#include <Geode/Geode.hpp>
#include <unordered_map>
#include "Geometry.hpp"

namespace wg {

// Caches the collision shape of every Solid / Hazard / Slope object once,
// buckets them by x for fast window queries, and re-reads only objects that
// turn out to be moving (move/rotate triggers).
class ObjectCache {
public:
    void clear();
    void build(cocos2d::CCArray* objects);
    // Fills `out` with shapes overlapping [xmin, xmax]. Refreshes moved objects.
    void query(float xmin, float xmax, std::vector<Quad const*>& out);
    // O(N) pass that notices objects that started moving outside the window.
    void sweepForMovers();
    size_t size() const { return m_recs.size(); }

private:
    struct Rec {
        GameObject* obj = nullptr;
        Quad quad;
        float ox = 0, oy = 0, w = 0, h = 0, rot = 0;
        bool dynamic = false;
        bool valid = false;
    };
    static constexpr float kBucket = 64.f;

    bool refresh(Rec& r); // returns true if geometry changed
    void addToBuckets(int idx);

    std::vector<Rec> m_recs;
    std::unordered_map<int, std::vector<int>> m_buckets;
    std::vector<int> m_dynamic;
    std::vector<unsigned> m_stamp;
    unsigned m_stampId = 0;
};

} // namespace wg
