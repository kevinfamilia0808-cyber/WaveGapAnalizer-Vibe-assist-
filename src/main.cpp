#include <Geode/Geode.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <algorithm>
#include <cmath>
#include <deque>
#include "Analyzer.hpp"
#include "ObjectCache.hpp"

using namespace geode::prelude;

namespace {

struct Cfg {
    bool enabled = true, collision = true, safe = true, narrow = true, paths = true, alts = true;
    double opacity = 0.35, margin = 0.0, scan = 300.0, narrowThresh = 6.0;
    std::string silView = "Off";
    double silMaxHeight = 150.0;
    bool silMarker = true;
    bool operator==(Cfg const&) const = default;
};

Cfg readCfg() {
    auto* m = Mod::get();
    Cfg c;
    c.enabled = m->getSettingValue<bool>("enabled");
    c.collision = m->getSettingValue<bool>("show-collision");
    c.safe = m->getSettingValue<bool>("show-safe");
    c.narrow = m->getSettingValue<bool>("show-narrow");
    c.paths = m->getSettingValue<bool>("show-paths");
    c.alts = m->getSettingValue<bool>("show-alternatives");
    c.opacity = m->getSettingValue<double>("opacity");
    c.margin = m->getSettingValue<double>("margin");
    c.scan = m->getSettingValue<double>("scan-distance");
    c.narrowThresh = m->getSettingValue<double>("narrow-threshold");
    c.silView = m->getSettingValue<std::string>("silhouette-view");
    c.silMaxHeight = m->getSettingValue<double>("silhouette-max-height");
    c.silMarker = m->getSettingValue<bool>("silhouette-player-marker");
    return c;
}

// ASSUMPTIONS (see README): commonly documented GD speeds, 240 physics steps/s.
float unitsPerSecond(float mult) {
    static const float table[5][2] = {{0.7f, 251.16f}, {0.9f, 311.58f}, {1.1f, 387.42f}, {1.3f, 468.f}, {1.6f, 576.f}};
    int best = 0;
    for (int i = 1; i < 5; ++i)
        if (std::fabs(table[i][0] - mult) < std::fabs(table[best][0] - mult)) best = i;
    return table[best][1];
}
constexpr float kPhysicsHz = 240.f;
constexpr float kRecomputeDX = 4.f;
constexpr float kRecomputeDY = 3.f;
constexpr int kForceEvery = 6;
constexpr float kMargin = 12.f;        // analysed beyond the visible window; must be > kRecomputeDX
constexpr float kBehindFrac = 0.3f;    // share of the view that shows what is BEHIND the wave
constexpr float kMiniSlope = 2.f;      // tan(63.43 deg)
constexpr float kNormalSlope = 1.f;    // tan(45 deg)

ccColor4F C(float r, float g, float b, float a) { return ccColor4F{r, g, b, a}; }

void poly4(CCDrawNode* n, CCPoint a, CCPoint b, CCPoint c, CCPoint d, ccColor4F fill) {
    CCPoint v[4] = {a, b, c, d};
    n->drawPolygon(v, 4, fill, 0.f, fill);
}

struct Strip { float x0, l0, h0, x1, l1, h1; };

// One analysed wave (player 1, or player 2 in dual mode).
struct Lane {
    bool active = false, analysed = false;
    wg::Result result;
    std::vector<wg::Quad const*> obs;
    std::vector<Strip> hist;          // survivable corridor, kept so it does not vanish behind the wave
    float aPx = 0, aPy = 0, aCam = 0; // wave position / camera at last analysis
    float camY = 0; bool camInit = false;
    float prevPy = 0; int lastDir = 0;
    std::deque<CCPoint> trail;
    float waveHalf = 5.f, slope = kNormalSlope;
    // silhouette layout (screen space)
    float rx = 0, ry = 0, rw = 0, rh = 0, scale = 1.f;
    CCDrawNode* world = nullptr;      // world-space overlay
    CCDrawNode* grey = nullptr;       // silhouette corridor (scrolls)
    CCDrawNode* trailNode = nullptr;
    CCDrawNode* marker = nullptr;
};

template <class Fn>
void forFreeStrips(wg::Result const& R, float slope, Fn&& emit) {
    for (size_t i = 0; i + 1 < R.cols.size(); ++i) {
        auto const& a = R.cols[i];
        auto const& b = R.cols[i + 1];
        wg::linkIntervals(a.freeSpace, b.freeSpace, (b.x - a.x) * slope, [&](size_t u, size_t v) {
            emit(a.x, a.freeSpace[u], b.x, b.freeSpace[v]);
        });
    }
}

// emit(x0, iv0, x1, iv1, route, viableBoth)
template <class Fn>
void forSetStrips(wg::Result const& R, std::vector<wg::ReachInterval> wg::Column::*set, float slope, Fn&& emit) {
    for (size_t i = 0; i + 1 < R.cols.size(); ++i) {
        auto const& a = R.cols[i];
        auto const& b = R.cols[i + 1];
        wg::linkIntervals(a.*set, b.*set, (b.x - a.x) * slope, [&](size_t u, size_t v) {
            auto const& A = (a.*set)[u];
            auto const& Bv = (b.*set)[v];
            emit(a.x, A.iv, b.x, Bv.iv, A.route, A.viable && Bv.viable);
        });
    }
}

} // namespace

class $modify(WGPlayLayer, PlayLayer) {
    struct Fields {
        wg::ObjectCache cache;
        Lane lanes[2];
        CCNode* panel = nullptr;
        CCLayerColor* panelBG = nullptr;
        Cfg cfg;
        bool haveCfg = false;
        bool p2OnTop = false;
        int prevActive = 0;
        float panelB = 0.f;
        int frame = 0, recomputes = 0;
        bool loggedHitbox = false;
    };

    void setupHasCompleted() {
        PlayLayer::setupHasCompleted();
        auto f = m_fields.self();
        f->cache.build(m_objects);

        f->panel = CCNode::create();
        f->panelBG = CCLayerColor::create(ccColor4B{0, 0, 0, 255});
        f->panel->addChild(f->panelBG, 0);
        for (int i = 0; i < 2; ++i) {
            Lane& L = f->lanes[i];
            L.world = CCDrawNode::create();
            m_objectLayer->addChild(L.world, 1000);
            L.grey = CCDrawNode::create();
            L.trailNode = CCDrawNode::create();
            L.marker = CCDrawNode::create();
            f->panel->addChild(L.grey, 1);
            f->panel->addChild(L.trailNode, 2);
            f->panel->addChild(L.marker, 3);
        }
        f->panel->setVisible(false);
        this->addChild(f->panel, 9000);
    }

    PlayerObject* playerFor(int i) { return i == 0 ? m_player1 : m_player2; }

    void clearLane(Lane& L) {
        L.world->clear(); L.grey->clear(); L.trailNode->clear(); L.marker->clear();
        L.trail.clear(); L.hist.clear();
        L.analysed = false; L.active = false; L.camInit = false;
    }

    void postUpdate(float dt) {
        PlayLayer::postUpdate(dt);
        auto f = m_fields.self();
        if (!f->panel || !m_player1) return;

        Cfg cfg = readCfg();
        bool cfgChanged = !f->haveCfg || !(cfg == f->cfg);
        f->cfg = cfg;
        f->haveCfg = true;
        bool silOn = cfg.silView == "Split screen" || cfg.silView == "Fullscreen";
        f->panelB = (float)cfg.scan * kBehindFrac;

        // which waves are active (player 2 only exists as a second wave in dual mode)
        bool act[2];
        float px[2] = {0, 0}, py[2] = {0, 0};
        int nActive = 0;
        for (int i = 0; i < 2; ++i) {
            PlayerObject* p = playerFor(i);
            act[i] = cfg.enabled && p && p->m_isDart && (i == 0 || m_gameState.m_isDualMode);
            if (act[i]) { px[i] = p->getPositionX(); py[i] = p->getPositionY(); ++nActive; }
        }
        for (int i = 0; i < 2; ++i) {
            Lane& L = f->lanes[i];
            if (!act[i]) { if (L.active || L.analysed) clearLane(L); continue; }
            if (!L.active) { L.active = true; L.analysed = false; L.camInit = false; L.trail.clear(); L.hist.clear(); L.prevPy = py[i]; }
        }
        if (nActive == 0) { f->panel->setVisible(false); f->prevActive = 0; return; }
        if (act[0] && act[1] && f->prevActive < 2) f->p2OnTop = py[1] > py[0]; // keep lane order stable
        bool layoutChanged = f->prevActive != nActive;
        f->prevActive = nActive;

        // ---- silhouette layout: one lane, or two stacked lanes in dual mode ----
        auto win = CCDirector::get()->getWinSize();
        float pw = cfg.silView == "Split screen" ? win.width * 0.5f : win.width;
        float panelX = cfg.silView == "Split screen" ? win.width * 0.5f : 0.f;
        f->panel->setVisible(silOn);
        if (silOn) {
            f->panelBG->setContentSize(CCSize{pw, win.height});
            f->panelBG->setPosition(ccp(panelX, 0));
            int slot = 0;
            for (int k = 0; k < 2; ++k) {
                int i = (nActive == 2 && f->p2OnTop) ? 1 - k : k; // k=0 is the TOP lane
                if (!act[i]) continue;
                Lane& L = f->lanes[i];
                float laneH = nActive == 2 ? win.height * 0.5f : win.height;
                L.rx = panelX; L.rw = pw; L.rh = laneH;
                L.ry = nActive == 2 ? (slot == 0 ? win.height * 0.5f : 0.f) : 0.f;
                L.scale = pw / (f->panelB + (float)cfg.scan);
                ++slot;
            }
        }

        ++f->frame;
        for (int i = 0; i < 2; ++i) {
            if (!act[i]) continue;
            Lane& L = f->lanes[i];
            PlayerObject* p = playerFor(i);

            // trail + direction
            float dy = py[i] - L.prevPy;
            L.lastDir = dy > 0.01f ? 1 : (dy < -0.01f ? -1 : 0);
            L.prevPy = py[i];
            if (silOn) {
                if (!L.trail.empty() && (px[i] < L.trail.back().x - 1.f || px[i] - L.trail.back().x > 200.f)) L.trail.clear();
                if (L.trail.empty() || std::fabs(px[i] - L.trail.back().x) >= 0.5f || std::fabs(py[i] - L.trail.back().y) >= 0.5f)
                    L.trail.push_back(ccp(px[i], py[i]));
                float keep = px[i] - f->panelB - 20.f;
                while (L.trail.size() > 1 && L.trail.front().x < keep) L.trail.pop_front();
            } else L.trail.clear();

            // CALM camera: stays still while the wave moves inside a dead zone, then eases
            // (the old version was locked to the wave, which made the view swim)
            if (silOn) {
                float halfView = L.rh * 0.5f / L.scale;
                if (!L.camInit) { L.camY = py[i]; L.camInit = true; }
                float dz = halfView * 0.4f, target = L.camY;
                if (py[i] > L.camY + dz) target = py[i] - dz;
                else if (py[i] < L.camY - dz) target = py[i] + dz;
                L.camY += (target - L.camY) * 0.12f;
            }

            bool moved = !L.analysed || std::fabs(px[i] - L.aPx) >= kRecomputeDX || std::fabs(py[i] - L.aPy) >= kRecomputeDY ||
                         (silOn && std::fabs(L.camY - L.aCam) >= kRecomputeDY);
            if (moved || cfgChanged || layoutChanged || f->frame % kForceEvery == 0)
                recompute(f, L, p, cfg, px[i], py[i], silOn);
            if (silOn) drawLiveSilhouette(f, L, px[i]);
        }
    }

    void recompute(Fields* f, Lane& L, PlayerObject* p, Cfg const& cfg, float px, float py, bool silOn) {
        CCRect pr = p->getObjectRect();          // wave hitbox read from the player (not hard coded)
        bool mini = p->m_vehicleSize < 0.8f;     // mini wave: steeper (63.43 deg, slope 2)
        L.slope = mini ? kMiniSlope : kNormalSlope;
        L.waveHalf = pr.size.width * 0.5f;

        wg::Params P;
        P.px = px; P.py = py;
        P.halfW = pr.size.width * 0.5f;
        P.halfH = pr.size.height * 0.5f;
        P.margin = (float)cfg.margin;
        P.slope = L.slope;
        P.yHalf = 300.f;
        P.behind = f->panelB + kMargin;
        P.scan = (float)cfg.scan + kMargin;
        if (!f->loggedHitbox) {
            f->loggedHitbox = true;
            log::info("[WaveGap] wave hitbox {} x {}, vehicleSize {} (mini={}) - validate vs in-game!",
                pr.size.width, pr.size.height, p->m_vehicleSize, mini);
        }

        if (++f->recomputes % 90 == 0) f->cache.sweepForMovers();
        float pad = P.halfW + P.margin + 2.f;
        f->cache.query(px - P.behind - pad, px + P.scan + pad, L.obs);
        wg::analyze(L.obs, P, L.result);
        L.aPx = px; L.aPy = py; L.aCam = silOn ? L.camY : py; L.analysed = true;

        updateHistory(f, L, cfg);
        float tickDy = unitsPerSecond(p->m_playerSpeed) / kPhysicsHz * L.slope;
        drawWorld(L, cfg, std::max((float)cfg.narrowThresh, 2.f * tickDy));
        if (silOn) drawGrey(f, L);
        else { L.grey->clear(); L.trailNode->clear(); L.marker->clear(); }
    }

    // Survivable corridor strips. Only gaps that are bounded above and below, not taller
    // than the max height, reachable from the wave AND leading somewhere (viable) are kept.
    // Everything else (open air, unreachable pockets, dead ends) stays black.
    void updateHistory(Fields* f, Lane& L, Cfg const& cfg) {
        auto const& R = L.result;
        float maxH = (float)cfg.silMaxHeight;
        auto ok = [&](wg::Interval const& v) { return v.lo > R.yLo + 0.01f && v.hi < R.yHi - 0.01f && v.size() <= maxH; };
        L.hist.erase(std::remove_if(L.hist.begin(), L.hist.end(), [&](Strip const& s) { return s.x0 >= L.aPx - 0.01f; }), L.hist.end());
        forSetStrips(R, &wg::Column::corridor, L.slope, [&](float x0, wg::Interval i0, float x1, wg::Interval i1, int, bool viable) {
            if (!viable || !ok(i0) || !ok(i1)) return;
            L.hist.push_back(Strip{x0, i0.lo, i0.hi, x1, i1.lo, i1.hi});
        });
        float drop = L.aPx - f->panelB - kMargin - 5.f;
        L.hist.erase(std::remove_if(L.hist.begin(), L.hist.end(), [&](Strip const& s) { return s.x1 < drop; }), L.hist.end());
    }

    void drawWorld(Lane& L, Cfg const& cfg, float narrowT) {
        auto* n = L.world;
        n->clear();
        float a = (float)cfg.opacity;
        auto const& R = L.result;

        if (cfg.collision) {
            for (auto const* q : L.obs) {
                CCPoint v[4];
                for (int i = 0; i < 4; ++i) v[i] = ccp(q->p[i].x, q->p[i].y);
                n->drawPolygon(v, 4, C(1, 0, 0, a * 0.55f), 0.6f, C(1, 0, 0, a));
            }
        }
        if (cfg.safe) {
            for (auto const& s : L.hist) { // survivable corridor BEHIND the wave (kept, not erased)
                if (s.x1 > L.aPx + 0.01f) continue;
                poly4(n, ccp(s.x0, s.l0), ccp(s.x1, s.l1), ccp(s.x1, s.h1), ccp(s.x0, s.h0), C(0, 1, 0, a * 0.30f));
            }
            forFreeStrips(R, L.slope, [&](float x0, wg::Interval i0, float x1, wg::Interval i1) { // open but not reachable
                if (x1 < L.aPx) return;
                poly4(n, ccp(x0, i0.lo), ccp(x1, i1.lo), ccp(x1, i1.hi), ccp(x0, i0.hi), C(0, 1, 0, a * 0.08f));
            });
        }
        if (cfg.safe || cfg.narrow) {
            forSetStrips(R, &wg::Column::reach, L.slope, [&](float x0, wg::Interval i0, float x1, wg::Interval i1, int, bool viable) {
                if (!viable) { // reachable but no way of surviving: not safe
                    if (cfg.safe) poly4(n, ccp(x0, i0.lo), ccp(x1, i1.lo), ccp(x1, i1.hi), ccp(x0, i0.hi), C(0, 1, 0, a * 0.08f));
                    return;
                }
                bool isNarrow = std::min(i0.size(), i1.size()) < narrowT;
                if (isNarrow && cfg.narrow) poly4(n, ccp(x0, i0.lo), ccp(x1, i1.lo), ccp(x1, i1.hi), ccp(x0, i0.hi), C(1, 0.55f, 0, a * 0.8f));
                else if (!isNarrow && cfg.safe) poly4(n, ccp(x0, i0.lo), ccp(x1, i1.lo), ccp(x1, i1.hi), ccp(x0, i0.hi), C(0, 1, 0, a * 0.5f));
            });
        }
        if (cfg.paths) {
            int main = R.mainRoute;
            forSetStrips(R, &wg::Column::reach, L.slope, [&](float x0, wg::Interval i0, float x1, wg::Interval i1, int route, bool viable) {
                if (!viable || (route != main && !cfg.alts)) return;
                n->drawSegment(ccp(x0, i0.lo), ccp(x1, i1.lo), 0.7f, C(0.2f, 0.5f, 1, a + 0.3f));
                n->drawSegment(ccp(x0, i0.hi), ccp(x1, i1.hi), 0.7f, C(0.2f, 0.5f, 1, a + 0.3f));
                n->drawSegment(ccp(x0, (i0.lo + i0.hi) * 0.5f), ccp(x1, (i1.lo + i1.hi) * 0.5f), 0.4f, C(1, 1, 1, a + 0.2f));
            });
        }
        if (R.deadColumn >= 0 && R.deadColumn < (int)R.cols.size()) {
            float x = R.cols[R.deadColumn].x;
            n->drawSegment(ccp(x, R.yLo), ccp(x, R.yHi), 1.0f, C(1, 0, 0, std::min(1.f, a + 0.4f)));
        }
    }

    // Silhouette: black background, solid grey = survivable corridor only.
    void drawGrey(Fields* f, Lane& L) {
        L.grey->clear();
        float s = L.scale;
        float halfY = L.rh * 0.5f / s - (kRecomputeDY + 1.f); // so the slow camera drift never spills into the other lane
        ccColor4F grey = C(0.55f, 0.55f, 0.55f, 1.f);
        for (auto const& st : L.hist) {
            auto cl = [&](float y) { return std::clamp(y - L.aCam, -halfY, halfY); };
            float l0 = cl(st.l0), h0 = cl(st.h0), l1 = cl(st.l1), h1 = cl(st.h1);
            if (h0 - l0 < 1e-3f && h1 - l1 < 1e-3f) continue;
            float X0 = (st.x0 - L.aPx) * s, X1 = (st.x1 - L.aPx) * s;
            poly4(L.grey, ccp(X0, l0 * s), ccp(X1, l1 * s), ccp(X1, h1 * s), ccp(X0, h0 * s), grey);
        }
    }

    // every frame: scroll the corridor, redraw the red trail and the red wave
    void drawLiveSilhouette(Fields* f, Lane& L, float px) {
        float s = L.scale, B = f->panelB;
        float cyLane = L.ry + L.rh * 0.5f;
        L.grey->setPosition(ccp(L.rx + (L.aPx - px + B) * s, cyLane - (L.camY - L.aCam) * s));

        L.trailNode->clear();
        L.marker->clear();
        if (!f->cfg.silMarker) return;
        auto X = [&](float x) { return L.rx + (x - px + B) * s; };
        auto Y = [&](float y) { return cyLane + (y - L.camY) * s; };
        ccColor4F red = C(1.f, 0.15f, 0.15f, 1.f);
        float lo = L.ry, hi = L.ry + L.rh;

        float r = std::max(0.7f, L.waveHalf * s * 0.4f);
        for (size_t i = 1; i < L.trail.size(); ++i) {
            float x0 = X(L.trail[i - 1].x), y0 = Y(L.trail[i - 1].y);
            float x1 = X(L.trail[i].x), y1 = Y(L.trail[i].y);
            if (x0 < L.rx || y0 < lo || y0 > hi || y1 < lo || y1 > hi) continue;
            L.trailNode->drawSegment(ccp(x0, y0), ccp(x1, y1), r, red);
        }
        float m = L.waveHalf * s;
        float cx = X(px), cy = Y(L.prevPy);
        if (cy < lo || cy > hi) return;
        float dx = 1.f, dy = (float)L.lastDir, len = std::sqrt(dx * dx + dy * dy);
        dx /= len; dy /= len;
        float nx = -dy, ny = dx;
        CCPoint dart[3] = {
            ccp(cx + dx * 1.7f * m, cy + dy * 1.7f * m),
            ccp(cx - dx * 1.0f * m + nx * 1.1f * m, cy - dy * 1.0f * m + ny * 1.1f * m),
            ccp(cx - dx * 1.0f * m - nx * 1.1f * m, cy - dy * 1.0f * m - ny * 1.1f * m)};
        L.marker->drawPolygon(dart, 3, red, 0.f, red);
        CCPoint box[4] = {ccp(cx - m, cy - m), ccp(cx + m, cy - m), ccp(cx + m, cy + m), ccp(cx - m, cy + m)};
        L.marker->drawPolygon(box, 4, C(0, 0, 0, 0), 1.f, C(1.f, 0.6f, 0.6f, 1.f));
    }
};
