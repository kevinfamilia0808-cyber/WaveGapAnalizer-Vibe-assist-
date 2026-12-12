#pragma once
// Corridor extraction + reachability. Pure algorithm, no Geometry Dash dependency.
//
// 1. Every obstacle is a convex quad. Its Minkowski sum with the wave hitbox box
//    (+ user margin) is the area where the wave CENTRE may not be. For a convex
//    quad the vertical slice of that sum at x equals the y-range of the quad
//    clipped to the slab [x-halfW-m, x+halfW+m], padded by halfH+m (see slabYRange).
//    So the wave is treated as a point and the slices are EXACT, not estimated.
// 2. Slices are taken at "breakpoint" columns: every obstacle corner x (+- the
//    hitbox half width, with a tiny epsilon pair for vertical edges) plus a coarse
//    safety grid. Between two breakpoints each boundary is a straight line, so the
//    corridor can be drawn exactly as trapezoids. (Where edges of two different
//    obstacles cross between breakpoints, error is bounded by the grid step.)
// 3. Reachability: free(i+1) INTERSECT expand(reach(i), dx*slope). Free but
//    unreachable space is kept separately. Splits become route ids (alternatives).
#include "Geometry.hpp"

namespace wg {

struct Params {
    float px = 0, py = 0;
    float halfW = 5, halfH = 5;
    float margin = 0;
    float scan = 300;         // how far ahead of px to analyse
    float behind = 0;         // how far BEHIND px to also compute free space (reach starts at px)
    float slope = 1.0f;   // ASSUMPTION (45 degree wave). Not validated for mini wave.
    float yHalf = 240;
    float grid = 2.0f;    // safety grid between breakpoints
    int maxCols = 3000;
};

struct ReachInterval { Interval iv; int route = 0; };

struct Column {
    float x = 0;
    std::vector<Interval> freeSpace;
    std::vector<ReachInterval> reach;
};

struct Result {
    std::vector<Column> cols;
    float yLo = 0, yHi = 0;
    int mainRoute = 0;
    int deadColumn = -1;  // first column with no reachable space, -1 if none
    int seedIdx = 0;      // column where the wave is (reachability starts here)
};

inline void analyze(std::vector<Quad const*> obs, Params const& P, Result& R) {
    R = Result{};
    float padX = P.halfW + P.margin, padY = P.halfH + P.margin;
    float xStart = P.px - P.behind;
    float xEnd = P.px + P.scan;
    R.yLo = P.py - P.yHalf; R.yHi = P.py + P.yHalf;

    // jump-over guard: step must stay below the thinnest padded obstacle
    float grid = std::min(P.grid, std::max(1.f, 0.8f * 2.f * padY));

    std::vector<float> xs;
    xs.reserve(1024);
    for (float x = xStart; x <= xEnd; x += grid) xs.push_back(x);
    xs.push_back(P.px);
    xs.push_back(xEnd);
    std::vector<Quad const*> inWin;
    for (auto const* q : obs) {
        if (q->maxX + padX < xStart || q->minX - padX > xEnd) continue;
        inWin.push_back(q);
        for (int i = 0; i < 4; ++i) {
            float vx = q->p[i].x;
            bool vertical = std::fabs(vx - q->p[(i + 1) % 4].x) < 1e-4f;
            for (float s : {-padX, padX}) {
                float x = vx + s;
                if (x < xStart || x > xEnd) continue;
                xs.push_back(x);
                if (vertical) { xs.push_back(x - 1e-3f); xs.push_back(x + 1e-3f); }
            }
        }
    }
    std::sort(xs.begin(), xs.end());
    xs.erase(std::unique(xs.begin(), xs.end(), [](float a, float b) { return std::fabs(a - b) < 2e-4f; }), xs.end());
    if ((int)xs.size() > P.maxCols) { // thin out, keep every k-th
        size_t k = (xs.size() + P.maxCols - 1) / P.maxCols;
        std::vector<float> t;
        for (size_t i = 0; i < xs.size(); i += k) t.push_back(xs[i]);
        xs.swap(t);
    }

    std::sort(inWin.begin(), inWin.end(), [](Quad const* a, Quad const* b) { return a->minX < b->minX; });
    std::vector<Quad const*> active;
    size_t next = 0;
    std::vector<Interval> blocked;
    R.cols.resize(xs.size());

    for (size_t i = 0; i < xs.size(); ++i) {
        Column& c = R.cols[i];
        c.x = xs[i];
        while (next < inWin.size() && inWin[next]->minX <= c.x + padX) active.push_back(inWin[next++]);
        active.erase(std::remove_if(active.begin(), active.end(),
                         [&](Quad const* q) { return q->maxX < c.x - padX; }), active.end());
        blocked.clear();
        for (auto const* q : active) {
            float a, b;
            if (!slabYRange(*q, c.x - padX, c.x + padX, a, b)) continue;
            if (b + padY < R.yLo || a - padY > R.yHi) continue;
            blocked.push_back({a - padY, b + padY});
        }
        std::sort(blocked.begin(), blocked.end(), [](Interval const& a, Interval const& b) { return a.lo < b.lo; });
        float cursor = R.yLo;
        for (auto const& b : blocked) {
            if (b.lo > cursor) c.freeSpace.push_back({cursor, std::min(b.lo, R.yHi)});
            cursor = std::max(cursor, b.hi);
            if (cursor >= R.yHi) break;
        }
        if (cursor < R.yHi) c.freeSpace.push_back({cursor, R.yHi});
    }
    if (R.cols.empty()) return;

    size_t seed = 0;
    while (seed + 1 < R.cols.size() && R.cols[seed].x < P.px - 2e-4f) ++seed;
    R.seedIdx = (int)seed;
    for (auto const& f : R.cols[seed].freeSpace)
        if (P.py >= f.lo && P.py <= f.hi) R.cols[seed].reach.push_back({{P.py, P.py}, 0});

    int nextRoute = 1;
    int lastAlive = R.cols[seed].reach.empty() ? -1 : (int)seed;
    for (size_t i = seed; i + 1 < R.cols.size(); ++i) {
        Column& cur = R.cols[i];
        Column& nxt = R.cols[i + 1];
        if (cur.reach.empty()) break;
        float d = (nxt.x - cur.x) * P.slope;
        std::vector<ReachInterval> cand;
        for (auto const& r : cur.reach) {
            float elo = r.iv.lo - d, ehi = r.iv.hi + d;
            int hits = 0;
            for (auto const& f : nxt.freeSpace) {
                float lo = std::max(elo, f.lo), hi = std::min(ehi, f.hi);
                if (lo > hi) continue;
                cand.push_back({{lo, hi}, hits == 0 ? r.route : nextRoute++});
                ++hits;
            }
        }
        std::sort(cand.begin(), cand.end(), [](ReachInterval const& a, ReachInterval const& b) { return a.iv.lo < b.iv.lo; });
        for (auto const& c : cand) {
            if (!nxt.reach.empty() && c.iv.lo <= nxt.reach.back().iv.hi) {
                nxt.reach.back().iv.hi = std::max(nxt.reach.back().iv.hi, c.iv.hi);
                nxt.reach.back().route = std::min(nxt.reach.back().route, c.route);
            } else nxt.reach.push_back(c);
        }
        if (!nxt.reach.empty()) lastAlive = (int)i + 1;
    }
    if (lastAlive < 0) { R.deadColumn = (int)seed; return; }
    if (lastAlive < (int)R.cols.size() - 1) R.deadColumn = lastAlive + 1;
    float best = -1;
    for (auto const& r : R.cols[lastAlive].reach)
        if (r.iv.size() > best) { best = r.iv.size(); R.mainRoute = r.route; }
}

// Which interval of column a continues into which interval of column b.
// (b may be reached from a if they overlap after allowing dy = dx*slope.)
template <class A, class B, class F>
inline void linkIntervals(std::vector<A> const& a, std::vector<B> const& b, float d, F&& cb) {
    auto ivA = [](A const& v) { if constexpr (requires { v.iv; }) return v.iv; else return v; };
    auto ivB = [](B const& v) { if constexpr (requires { v.iv; }) return v.iv; else return v; };
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < b.size(); ++j) {
            Interval x = ivA(a[i]), y = ivB(b[j]);
            if (y.lo <= x.hi + d && y.hi >= x.lo - d) cb(i, j);
        }
}

} // namespace wg
