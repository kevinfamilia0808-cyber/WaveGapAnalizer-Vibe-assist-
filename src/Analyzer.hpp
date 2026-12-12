#pragma once
// Corridor extraction + reachability + survivability. Pure algorithm, no GD dependency.
//
// 1. Every obstacle is a convex polygon. Its Minkowski sum with the wave hitbox box
//    (+ user margin) is where the wave CENTRE may not be. For a convex polygon the
//    vertical slice of that sum at x is the y-range of the polygon clipped to the slab
//    [x-halfW-m, x+halfW+m], padded by halfH+m (see slabYRange). Exact, not estimated.
// 2. Slices are taken at breakpoint columns (every obstacle corner x +- hitbox half
//    width, epsilon pairs for vertical edges, plus a coarse safety grid) so corridor
//    edges are straight lines between columns.
// 3. Two reachability sets, both limited by the wave slope (|dy| <= dx * slope):
//      reach    : starts from the wave's exact y            (what it can do from here)
//      corridor : starts from the WHOLE free gap the wave is in (stable corridor shape)
// 4. Survivability: an interval is "viable" only if some path continues from it to the
//    end of the window (or, if nothing gets that far, to the farthest column reached).
//    Reachable-but-doomed pockets are NOT viable.
#include "Geometry.hpp"

namespace wg {

struct Params {
    float px = 0, py = 0;
    float halfW = 5, halfH = 5;
    float margin = 0;
    float scan = 300;         // how far ahead of px to analyse
    float behind = 0;         // how far BEHIND px to also compute free space
    float slope = 1.0f;       // |dy/dx|: 1.0 normal wave (45 deg), 2.0 mini wave (63.43 deg)
    float yHalf = 240;
    float grid = 2.0f;
    int maxCols = 3000;
};

struct ReachInterval { Interval iv; int route = 0; bool viable = false; };

struct Column {
    float x = 0;
    std::vector<Interval> freeSpace;
    std::vector<ReachInterval> reach;
    std::vector<ReachInterval> corridor;
};

struct Result {
    std::vector<Column> cols;
    float yLo = 0, yHi = 0;
    int mainRoute = 0;
    int deadColumn = -1;  // first column with no reachable space, -1 if none
    int seedIdx = 0;
};

inline void analyze(std::vector<Quad const*> obs, Params const& P, Result& R) {
    R = Result{};
    float padX = P.halfW + P.margin, padY = P.halfH + P.margin;
    float slope = std::max(0.1f, P.slope);
    float xStart = P.px - P.behind;
    float xEnd = P.px + P.scan;
    R.yLo = P.py - P.yHalf; R.yHi = P.py + P.yHalf;

    // jump-over guard: the vertical travel per step (dx*slope) must stay below the
    // thinnest padded obstacle, so a route can never hop over an obstacle between columns
    float grid = std::min(P.grid, std::max(0.5f, 0.8f * 2.f * padY / slope));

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
    if ((int)xs.size() > P.maxCols) {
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
    int nextRoute = 1;

    // forward propagation of a reachable set; `whole` seeds the entire free gap, else the exact y
    auto run = [&](std::vector<ReachInterval> Column::*set, bool whole) -> int {
        Column& s0 = R.cols[seed];
        for (auto const& f : s0.freeSpace)
            if (P.py >= f.lo && P.py <= f.hi) (s0.*set).push_back({whole ? f : Interval{P.py, P.py}, 0, false});
        int last = (s0.*set).empty() ? -1 : (int)seed;
        for (size_t i = seed; i + 1 < R.cols.size(); ++i) {
            Column& cur = R.cols[i];
            Column& nxt = R.cols[i + 1];
            if ((cur.*set).empty()) break;
            float d = (nxt.x - cur.x) * slope;
            std::vector<ReachInterval> cand;
            for (auto const& r : (cur.*set)) {
                float elo = r.iv.lo - d, ehi = r.iv.hi + d;
                int hits = 0;
                for (auto const& f : nxt.freeSpace) {
                    float lo = std::max(elo, f.lo), hi = std::min(ehi, f.hi);
                    if (lo > hi) continue;
                    cand.push_back({{lo, hi}, hits == 0 ? r.route : nextRoute++, false});
                    ++hits;
                }
            }
            std::sort(cand.begin(), cand.end(), [](ReachInterval const& a, ReachInterval const& b) { return a.iv.lo < b.iv.lo; });
            for (auto const& c : cand) {
                auto& out = (nxt.*set);
                if (!out.empty() && c.iv.lo <= out.back().iv.hi) {
                    out.back().iv.hi = std::max(out.back().iv.hi, c.iv.hi);
                    out.back().route = std::min(out.back().route, c.route);
                } else out.push_back(c);
            }
            if (!(nxt.*set).empty()) last = (int)i + 1;
        }
        return last;
    };

    // survivability: mark intervals from which a path continues to column `last`
    auto prune = [&](std::vector<ReachInterval> Column::*set, int last) {
        if (last < 0) return;
        for (auto& r : (R.cols[last].*set)) r.viable = true;
        for (int i = last - 1; i >= (int)seed; --i) {
            float d = (R.cols[i + 1].x - R.cols[i].x) * slope;
            for (auto& a : (R.cols[i].*set))
                for (auto const& b : (R.cols[i + 1].*set))
                    if (b.viable && b.iv.lo <= a.iv.hi + d && b.iv.hi >= a.iv.lo - d) { a.viable = true; break; }
        }
    };

    int lastAlive = run(&Column::reach, false);
    int lastCorr = run(&Column::corridor, true);
    prune(&Column::reach, lastAlive);
    prune(&Column::corridor, lastCorr);

    if (lastAlive < 0) { R.deadColumn = (int)seed; return; }
    if (lastAlive < (int)R.cols.size() - 1) R.deadColumn = lastAlive + 1;
    float best = -1;
    for (auto const& r : R.cols[lastAlive].reach)
        if (r.iv.size() > best) { best = r.iv.size(); R.mainRoute = r.route; }
}

// Which interval of column a continues into which interval of column b.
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
