# Skate 3 CE plugin — design & requirements (Task 6 target)

Status: **target chosen, not implemented yet.** This note records the agreed direction and the
requirements the Task 6 adapter (`rl_mechanics_skate3` C ABI + plugin DLL) has to meet.

## Requirements (from the user)

* Ship as a **Skate 3 Community Edition plugin mod** (like *First Person Bhop*): x64 DLL exporting
  `s3_plugin_api`, packed in an `.sce` of type `plugin`.
* **Regular skater stays the default.** When the mod is off / the player is not in a car, Skate 3
  plays exactly as normal.
* **The car and the ball can be spawned in** at will.
* **Enter the car:** walk up to the spawned car as the skater and press a button to get in — an
  instant hand-off (no enter animation, no cutscene). **Exit at will** (same button / dedicated key)
  back to your normal skater standing next to the car.
* **Works on any map**: no map data, no arena mesh shipped; ground/walls/props come from the game's
  own world collision.
* Route chosen for now: **A — plugin only**, using the CE plugin ABI v1 today; a small ABI extension
  (draw sphere/box/mesh) is requested upstream so the car and ball become visible.
* Engine-agnostic core stays pure Rust; all Skate 3 specifics live in the adapter crate.

## What the CE plugin ABI v1 gives us

Source: `skate3-ce-src/modding/include/skate3/modding/plugin_abi.h`,
`research/modding/PLUGINS.md`, `plugins/bhop`.

| Capability | ABI v1 |
|---|---|
| Input: pad (XInput layout), keyboard, mouse, wheel | ✅ `S3PluginFrame` |
| Player / camera positions, frame time | ✅ |
| Sphere **sweep through the world's collision** (ground, buildings, rails, props) | ✅ `host->sweep(a, b, radius, &hit)` |
| Take the player: hide + pin the skater, own camera (eye / forward / FOV), stream world around focus | ✅ `possess`, `eye`, `forward`, `fov_y_degrees`, `focus` |
| Put the skater on foot (teleport + facing) | ✅ `place`, `place_at`, `place_forward` |
| HUD text line + crosshair | ✅ |
| Mod settings rows (saved, shown on Game Settings > Mods) | ✅ `S3PluginSetting` |
| Draw custom 3D meshes (car, ball) | ❌ not in v1 — requested ABI extension |

Coordinates are the game's world: **metres, +Y up**. RL core uses **uu, +Z up** → adapter maps
`(x, y, z)_RL → (x, z, y)_S3 * metres_per_uu` (stock `0.01`) with +Z up → +Y up.
Input mapping (draft): left stick = throttle/steer, right stick = pitch/yaw/roll, A = jump
(double-tap for double jump, direction + jump for dodge), X/RB = boost, B = handbrake,
Y = enter/exit car, D-pad = spawn car / spawn ball / reset ball.

## Session flow (plugin state machine)

1. **Skater mode (default)** — plugin does not possess; Skate 3 runs normally. The plugin only
   listens for the spawn keys (spawn car at a free spot in front of the skater, spawn/reset ball).
2. Skater walks near the car → HUD prompt "Press Y to enter". Pressing it calls `possess`:
   skater is hidden & pinned by the game, the plugin's camera becomes a chase camera, and our car
   state is initialised from the skater's position/facing. No animation.
3. **Car mode** — fixed 120 Hz RL ticks (accumulator over frame time): car physics, boost,
   jump/double-jump/dodge, aerial control, ball physics; world bounces via `host->sweep`.
   HUD shows speed / boost / supersonic.
4. Press Y (or the exit key) at any time → release `possess`, `place` the skater on foot next to the
   car (facing it / the car's heading); back to step 1. Ball and car stay where they are.

## Adapter boundary

* `crates/rl_mechanics` — pure Rust core (this repo), no Skate 3 or engine types.
* `crates/rl_mechanics` provides the adapter surface (Task 5): `Units` for the metres / +Y-up
  frame conversion, `CollisionWorld` implemented over `host->sweep` (sphere sweep for the ball
  and, where usable, rays for the car ground probe), and `Simulation<W>` as the tick loop.
* `crates/rl_mechanics_skate3` (Task 6) — C ABI (`cdylib`) around the core: flat C structs for
  inputs/state, world-sweep callback (implemented over `host->sweep`), unit conversion, tick
  accumulator. A thin `plugin.dll` implementing `s3_plugin_api` v1 links/calls it.
* Loading for development: the game loads plugin folders beside the exe, in `local\plugins`, or
  `--plugins-dir DIR`; the launcher only installs `.sce` packs whose DLL is signed with the CE
  release key (`SCE_ALLOW_UNSIGNED_PLUGINS=1` lets a developer install an unsigned build).

## Open items for Task 6

* Upstream CE plugin ABI extension for drawing the car + ball (or a built-in-mod fork as plan B).
* Final key bindings (pad + keyboard) — defaults above are a draft.
