#include <Geode/Geode.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <algorithm>
#include <cmath>
#include "Analyzer.hpp"
#include "ObjectCache.hpp"

using namespace geode::prelude;

namespace {

struct Cfg {
    bool enabled = true, collision = true, safe = true, narrow = true, paths = true, alts = true;
    double opacity = 0.35, margin = 0.0, scan = 300.0, narrowThresh = 6.0;
    std::string silView = "Off";
    bool silReachOnly = true;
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
    c.silReachOnly = m->getSettingValue<bool>("silhouette-reachable-only");
    return c;
}

// Player speed multiplier (PlayerObject::m_playerSpeed) -> units per second.
// Values are the commonly documented GD speeds; used only to estimate how far the
// wave moves per physics step. ASSUMPTION: 240 physics steps/s (see README).
float unitsPerSecond(float mult) {
    static const float table[5][2] = {{0.7f, 251.16f}, {0.9f, 311.58f}, {1.1f, 387.42f}, {1.3f, 468.f}, {1.6f, 576.f}};
    int best = 0;
    for (int i = 1; i < 5; ++i)
        if (std::fabs(table[i][0] - mult) < std::fabs(table[best][0] - mult)) best = i;
    return table[best][1];
}
constexpr float kPhysicsHz = 240.f;
constexpr float kRecomputeDX = 8.f;   // re-analyse after the wave moved this far
constexpr float kRecomputeDY = 8.f;
constexpr int kForceEvery = 6;        // ...or every N frames (catches moving geometry)
constexpr float kPanelLead = 10.f;    // > kRecomputeDX so panel content never spills left

ccColor4F C(float r, float g, float b, float a) { return ccColor4F{r, g, b, a}; }

void poly4(CCDrawNode* n, CCPoint a, CCPoint b, CCPoint c, CCPoint d, ccColor4F fill) {
    CCPoint v[4] = {a, b, c, d};
    n->drawPolygon(v, 4, fill, 0.f, fill);
}

// emit(x0, iv0, x1, iv1) once per connected pair of intervals in adjacent columns.
template <class Fn>
void forStrips(wg::Result const& R, bool reachOnly, Fn&& emit) {
    for (size_t i = 0; i + 1 < R.cols.size(); ++i) {
        auto const& a = R.cols[i];
        auto const& b = R.cols[i + 1];
        float d = (b.x - a.x) * 1.0f; // slope 1 (same assumption as the analyzer)
        if (reachOnly) {
            wg::linkIntervals(a.reach, b.reach, d, [&](size_t u, size_t v) {
                emit(a.x, a.reach[u].iv, b.x, b.reach[v].iv, a.reach[u].route);
            });
        } else {
            wg::linkIntervals(a.freeSpace, b.freeSpace, d, [&](size_t u, size_t v) {
                emit(a.x, a.freeSpace[u], b.x, b.freeSpace[v], -1);
            });
        }
    }
}

} // namespace

class $modify(WGPlayLayer, PlayLayer) {
    struct Fields {
        wg::ObjectCache cache;
        wg::Result result;
        std::vector<wg::Quad const*> obs;
        CCDrawNode* draw = nullptr;     // world-space overlay (inside m_objectLayer)
        CCNode* panel = nullptr;        // screen-space silhouette panel
        CCLayerColor* panelBG = nullptr;
        CCDrawNode* panelDraw = nullptr;
        Cfg cfg;
        bool haveCfg = false;
        bool analysed = false;
        float aPx = 0, aPy = 0;         // wave position at last analysis
        float panelScale = 1.f, panelX = 0.f, panelH = 0.f;
        int frame = 0, recomputes = 0;
        bool loggedHitbox = false;
    };

    void setupHasCompleted() {
        PlayLayer::setupHasCompleted();
        auto f = m_fields.self();
        f->cache.build(m_objects);

        f->draw = CCDrawNode::create();
        m_objectLayer->addChild(f->draw, 1000);

        f->panel = CCNode::create();
        f->panelBG = CCLayerColor::create(ccColor4B{0, 0, 0, 255});
        f->panelDraw = CCDrawNode::create();
        f->panel->addChild(f->panelBG, 0);
        f->panel->addChild(f->panelDraw, 1);
        f->panel->setVisible(false);
        this->addChild(f->panel, 9000);
    }

    void postUpdate(float dt) {
        PlayLayer::postUpdate(dt);
        auto f = m_fields.self();
        if (!f->draw || !m_player1) return;

        Cfg cfg = readCfg();
        bool cfgChanged = !f->haveCfg || !(cfg == f->cfg);
        f->cfg = cfg;
        f->haveCfg = true;

        auto hideAll = [&]() {
            f->draw->clear();
            f->panelDraw->clear();
            f->panel->setVisible(false);
            f->analysed = false;
        };
        if (!cfg.enabled || !m_player1->m_isDart) { // only analyse while the player is a wave
            if (f->analysed) hideAll();
            return;
        }

        float px = m_player1->getPositionX(), py = m_player1->getPositionY();
        ++f->frame;
        bool moved = !f->analysed || std::fabs(px - f->aPx) >= kRecomputeDX || std::fabs(py - f->aPy) >= kRecomputeDY;
        if (moved || cfgChanged || f->frame % kForceEvery == 0) {
            recompute(f, cfg, px, py);
        }
        updatePanelScroll(f, px, py);
    }

    void recompute(Fields* f, Cfg const& cfg, float px, float py) {
        // wave hitbox, read from the player itself (NOT hard coded)
        CCRect pr = m_player1->getObjectRect();
        wg::Params P;
        P.px = px; P.py = py;
        P.halfW = pr.size.width * 0.5f;
        P.halfH = pr.size.height * 0.5f;
        P.margin = (float)cfg.margin;
        P.scan = (float)cfg.scan;
        if (!f->loggedHitbox) {
            f->loggedHitbox = true;
            log::info("[WaveGap] wave hitbox from PlayerObject::getObjectRect = {} x {} (validate vs in-game!)", pr.size.width, pr.size.height);
        }

        if (++f->recomputes % 90 == 0) f->cache.sweepForMovers();
        float pad = P.halfW + P.margin + 2.f;
        f->cache.query(px - pad, px + P.scan + pad, f->obs);
        wg::analyze(f->obs, P, f->result);

        f->aPx = px; f->aPy = py; f->analysed = true;

        // physics-step size -> minimum corridor height the wave can realistically follow
        float tickDy = unitsPerSecond(m_player1->m_playerSpeed) / kPhysicsHz * P.slope;
        float narrowT = std::max((float)cfg.narrowThresh, 2.f * tickDy);

        drawWorld(f, cfg, narrowT);
        drawPanel(f, cfg);
    }

    void drawWorld(Fields* f, Cfg const& cfg, float narrowT) {
        auto* n = f->draw;
        n->clear();
        float a = (float)cfg.opacity;
        auto const& R = f->result;

        if (cfg.collision) {
            for (auto const* q : f->obs) {
                CCPoint v[4];
                for (int i = 0; i < 4; ++i) v[i] = ccp(q->p[i].x, q->p[i].y);
                n->drawPolygon(v, 4, C(1, 0, 0, a * 0.55f), 0.6f, C(1, 0, 0, a));
            }
        }
        if (cfg.safe) { // geometrically open, but NOT reachable: very faint
            forStrips(R, false, [&](float x0, wg::Interval i0, float x1, wg::Interval i1, int) {
                poly4(n, ccp(x0, i0.lo), ccp(x1, i1.lo), ccp(x1, i1.hi), ccp(x0, i0.hi), C(0, 1, 0, a * 0.10f));
            });
        }
        if (cfg.safe || cfg.narrow) { // reachable: green, or orange when narrow
            forStrips(R, true, [&](float x0, wg::Interval i0, float x1, wg::Interval i1, int) {
                bool isNarrow = std::min(i0.size(), i1.size()) < narrowT;
                if (isNarrow && cfg.narrow) poly4(n, ccp(x0, i0.lo), ccp(x1, i1.lo), ccp(x1, i1.hi), ccp(x0, i0.hi), C(1, 0.55f, 0, a * 0.8f));
                else if (!isNarrow && cfg.safe) poly4(n, ccp(x0, i0.lo), ccp(x1, i1.lo), ccp(x1, i1.hi), ccp(x0, i0.hi), C(0, 1, 0, a * 0.5f));
            });
        }
        if (cfg.paths) { // blue = reachable boundaries, white = centre line
            int main = R.mainRoute;
            forStrips(R, true, [&](float x0, wg::Interval i0, float x1, wg::Interval i1, int route) {
                if (route != main && !cfg.alts) return;
                n->drawSegment(ccp(x0, i0.lo), ccp(x1, i1.lo), 0.7f, C(0.2f, 0.5f, 1, a + 0.3f));
                n->drawSegment(ccp(x0, i0.hi), ccp(x1, i1.hi), 0.7f, C(0.2f, 0.5f, 1, a + 0.3f));
                n->drawSegment(ccp(x0, (i0.lo + i0.hi) * 0.5f), ccp(x1, (i1.lo + i1.hi) * 0.5f), 0.4f, C(1, 1, 1, a + 0.2f));
            });
        }
        if (R.deadColumn >= 0 && R.deadColumn < (int)R.cols.size()) { // no route beyond this x
            float x = R.cols[R.deadColumn].x;
            n->drawSegment(ccp(x, R.yLo), ccp(x, R.yHi), 1.0f, C(1, 0, 0, std::min(1.f, a + 0.4f)));
        }
    }

    // Independent silhouette: black background, solid grey corridor, nothing else.
    void drawPanel(Fields* f, Cfg const& cfg) {
        bool split = cfg.silView == "Split screen";
        bool full = cfg.silView == "Fullscreen";
        if (!split && !full) {
            f->panel->setVisible(false);
            f->panelDraw->clear();
            return;
        }
        auto win = CCDirector::get()->getWinSize();
        float w = split ? win.width * 0.5f : win.width;
        f->panelX = split ? win.width * 0.5f : 0.f;
        f->panelH = win.height;
        f->panelBG->setContentSize(CCSize{w, win.height});
        f->panelBG->setPosition(ccp(f->panelX, 0));
        f->panel->setVisible(true);

        // ONE uniform scale for x and y => true proportions
        f->panelScale = w / ((float)cfg.scan + 2.f * kPanelLead);
        float s = f->panelScale;
        float halfY = win.height * 0.5f / s - (kRecomputeDY + 1.f); // clamp so scrolling never spills

        auto* n = f->panelDraw;
        n->clear();
        float px = f->aPx, py = f->aPy;
        ccColor4F grey = C(0.55f, 0.55f, 0.55f, 1.f);
        forStrips(f->result, cfg.silReachOnly, [&](float x0, wg::Interval i0, float x1, wg::Interval i1, int) {
            auto cl = [&](float y) { return std::clamp(y - py, -halfY, halfY); };
            float l0 = cl(i0.lo), h0 = cl(i0.hi), l1 = cl(i1.lo), h1 = cl(i1.hi);
            if (h0 - l0 < 1e-3f && h1 - l1 < 1e-3f) return;
            float X0 = (x0 - px) * s, X1 = (x1 - px) * s;
            poly4(n, ccp(X0, l0 * s), ccp(X1, l1 * s), ccp(X1, h1 * s), ccp(X0, h0 * s), grey);
        });
    }

    void updatePanelScroll(Fields* f, float px, float py) {
        if (!f->panel || !f->panel->isVisible()) return;
        float s = f->panelScale;
        f->panelDraw->setPosition(ccp(
            f->panelX + kPanelLead * s - (px - f->aPx) * s,
            f->panelH * 0.5f - (py - f->aPy) * s));
    }
};
