# WaveGap Analyzer (Geode mod) — v0.1.0, UNTESTED IN-GAME

Visualisation only. It never presses, holds or releases any input.

## STATUS — read first
* The geometry + reachability algorithm (`src/Geometry.hpp`, `src/Analyzer.hpp`) is pure C++ and
  WAS compiled and unit-tested outside the game (exact Minkowski boundary vs hand-computed
  diamond: max error 0.0000 units; ~0.05 ms per analysis on a zig-zag corridor,
  ~4 ms worst case with 400 obstacles in 600 units).
* The Geode glue (`src/main.cpp`, `src/ObjectCache.cpp`) has NOT been compiled against the SDK
  (no network / SDK in the environment that wrote it) and NOT run in-game. Expect to fix compile
  errors on the first CI run. Hitboxes are NOT validated against real death behaviour yet.

## Bindings used (checked on docs.geode-sdk.org)
GameObject: `getObjectRect()`, `getOrientedBox()`, `updateOrientedBox()`, `getObjectRotation()`,
`m_objectType`, `m_isGroupDisabled`, `m_isOrientedBoxDirty`. OBB2D: `m_corners`.
Not verified on the docs page (taken from common Geode usage — fix if the compiler complains):
`PlayLayer::setupHasCompleted`, `PlayLayer::postUpdate`, `GJBaseGameLayer::m_objects`,
`m_objectLayer`, `m_player1`, `PlayerObject::m_isDart`, `PlayerObject::m_playerSpeed`,
`GameObjectType::{Solid,Hazard,Slope}`.

## How it works
1. At level load every Solid / Hazard / Slope object's collision shape is cached once
   (rect if not rotated, OBB corners if rotated) and bucketed by x.
2. Wave hitbox size is read from `PlayerObject::getObjectRect()` at runtime.
3. Each obstacle is Minkowski-summed with the hitbox (+ margin), so the wave centre is a point.
   Corridor boundaries are sampled at every obstacle corner x (± hitbox) so edges are exact
   straight lines; drawn as trapezoids -> sharp silhouette, not stair-steps.
4. Reachability: free(i+1) ∩ expand(reach(i), dx·slope). Open-but-unreachable space is drawn
   faint green. Splits = alternative routes. First column with no reachable space = red line.
5. Moving objects: shapes are re-read when their rect/rotation changes; known movers are always
   re-checked, a full sweep runs every 90 analyses.

## Colours
RED collision · GREEN reachable safe · ORANGE narrow · BLUE reachable boundaries · WHITE centre
line · faint green = open but unreachable.

## Silhouette view (setting "Silhouette view")
Black background, solid grey corridor, nothing else, separate from gameplay (split-screen right
half, or fullscreen). Same scale on both axes (true proportions).

## KNOWN LIMITATIONS (not faked)
* Slopes are drawn/collided as their full rectangle, not triangles (slope-triangle bindings have no
  iOS address in the docs I checked). Slope-heavy waves will look too blocked.
* Floor/ceiling are not obstacles. Open space above/below simply shows as open.
* Wave slope is assumed 1.0 (45°). Mini wave NOT validated.
* Narrow-gap rule assumes 240 physics steps/s; speed table is the commonly documented one.
* Portals (size/gravity/speed), dual mode, mirror portal, and objects with special collision
  (e.g. spawn/animated hazards, passable blocks) are not analysed. Gravity direction does not
  change a free-flying wave's reachable space, so it is not needed for the corridor.
* Only active while the player is a wave. Only player 1.
* Edge crossings between two DIFFERENT obstacles between breakpoints: error ≤ grid step (2 units).

## Validation checklist (do before trusting it)
1. Check the logged hitbox size ("[WaveGap] wave hitbox ...") against the real wave.
2. Fly a wave into the red edge of a block and a spike: do you die exactly at the orange/edge?
3. Test rotated spikes / diamonds, then a mini wave, then 4 speeds.

## Build (GitHub Actions)
Push this folder to a GitHub repo -> Actions -> "Build Geode Mod" -> run. Download "Build Output".
If CI says the Geode version in mod.json is wrong, change `"geode"` to the version you use.
