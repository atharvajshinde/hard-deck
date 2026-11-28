# Hard Deck → Accurate 4th‑Gen Jet Combat Game (Linux, C++20)

## Context

`harddeck` is a ~5.4 kLOC C++20 / SDL3 / OpenGL 4.5 tech demo: 6‑DOF RK4 rigid body, ISA‑1976 atmosphere, toy turbofan, hydraulics/electrics, physically‑damped steam gauges, a reflector gunsight, a 20 mm gun and a kinematic target drone, plus a Qt6 launcher that passes CLI flags. It looks plausible (see `scratch/combat_hit.png`) but it isn't a game. It has no missions, no opponent that fights back, no damage and no win/lose state. It also isn't accurate: the aero is hand‑tuned polynomials, the systems belong to different eras, and several bugs are frame‑rate dependent.

**Goal:** turn it into a real single‑player combat flight game built around one coherent **F‑16‑class 4th‑gen fighter**. Its flight model is driven by public‑domain NASA wind‑tunnel data and checked against published reference cases. It has FBW, a HUD, radar, a gun and IR missiles, AI opponents that fly the same physics, mission‑based play, and the Qt launcher extended into the front end.

**Decisions made with the user:** 4th‑gen modern airframe · v1 = single‑player missions (gunnery, 1v1, 2v2, intercept) with AI, damage, crashes and debrief · keep and extend the Qt launcher.

---

## 1. Analysis: what exists and what's wrong

### Worth keeping (reuse, don't rewrite)
| Asset | File | Fate |
|---|---|---|
| Lock‑free triple buffer | `src/core/RingBuffer.hpp` (`TripleBuffer`) | Keep for sim→render and input→sim handoff |
| Vec3/Quat/Mat4, reverse‑Z projection | `src/core/MathTypes.hpp` | Keep; add Mat3, table interpolation, double‑precision camera‑relative transforms |
| ISA‑1976 with geopotential conversion | `src/core/Atmosphere.cpp` | Keep; raise the 20 km clamp to 32 km and add ISA deviation / QNH |
| 13‑state quaternion RK4 + full Ixz cross‑coupling | `src/core/RigidBody6DOF.cpp` (`computeDerivatives`, `stepRK4`) | Keep the integrator and EOM; replace `computeAerodynamics` with table aero; add variable mass/CG and engine angular momentum as a vector |
| Pitot‑static capillary lag, VSI, needle 2nd‑order dynamics | `src/systems/PhysicalInstruments.cpp` | Reuse for **standby** ASI/altimeter/ADI and the air‑data computer |
| Dual 3000 psi hydraulics, hinge‑moment blowback | `src/systems/ElectricalHydraulicNetwork.cpp` | Maps directly onto F‑16 hyd A/B; extend the electrics (main gen, standby gen, EPU, battery) |
| Collimated reflector‑glass shader | `CockpitMeshRenderer.cpp` sight pass | Reuse the technique for the **HUD combiner** |
| Font atlas + 2D/3D text batching | `FontAtlasData.hpp`, `addText2D/3D` | Reuse for HUD, MFDs and UFC |
| Procedural audio synth | `src/audio/SimAudio.cpp` | Keep the architecture; add missile tones, RWR and voice‑style warnings |
| Qt launcher | `launcher/` | Extend (section 7) |

### Accuracy and correctness defects found
1. **The FCS runs on the render thread at variable `frameDt`** (`main.cpp:447‑502`). Control laws and the 14/s smoothing depend on frame rate. Control then passes render → 60 Hz systems (actuator slew) → 240 Hz physics through relaxed atomics, which adds 1–3 frames of non‑deterministic latency.
2. **Weapons are stepped on the render thread with `frameDt`** (`main.cpp:528`). Collision uses a point‑in‑sphere test, so at 1030 m/s a round moves about 17 m per frame, more than the 9.6 m sphere diameter. Rounds **tunnel through the target**.
3. **The interpolator never interpolates.** `interpolate(getMonotonicSeconds())` uses "now", which is always ≥ the newest snapshot, so alpha is clamped to 1 (`RingBuffer.hpp:90`, `main.cpp:444`). It needs to render at `now − dt_phys`.
4. **Data races.** `instruments.pullHorizonCageKnob()` and `fdm.getState()` are called from the render thread while other threads mutate them (`main.cpp:343,348,364`). `SimAudio::m_telem` is copied across threads without synchronization.
5. **A cold‑and‑dark start can never complete.** `starter_engaged` is hard‑coded `false` (`main.cpp:149`).
6. **Inclinometer double‑counts gravity.** `drivingAccel = -a_y + g·sin(roll)` (`PhysicalInstruments.cpp:101`). `accelerations` is already specific force, so the ball deflects in a coordinated turn.
7. **IAS uses the incompressible formula** `sqrt(2qc/ρ0)` (`PhysicalInstruments.cpp:148`). It should use the compressible CAS (St Venant) formula, plus Rayleigh pitot above Mach 1.
8. **Mass and inertia are constant.** Fuel burn never changes mass or CG.
9. **No adverse yaw.** There is no `Cnδa`, no `α̇` damping, and no Mach dependence on control power or `Cmα`. Stall is a symmetric sigmoid with no departure or spin behavior.
10. **No ground model.** `z` is clamped to 0, so the aircraft slides on an invisible plane and crashes are never detected. Wind is a constant vector with no turbulence.
11. **The "drone AI" teleports.** It is re‑steered to stay 150–520 m ahead of the player (`WeaponsSystem.cpp:192‑204`) and has no physics.
12. **The gunsight lead is ad hoc** (`0.16 × rates`) rather than lead computed from time of flight and range.
13. **16 of the 32 cockpit dials are fake.** They show `needle[i % 19] * 0.5` (`PhysicalInstruments.cpp:183`).
14. **Build hazards.** `-march=alderlake` and `-ffast-math` make the binary non‑portable and non‑deterministic and hide NaNs. Threads are pinned to cores 0/4/2 assuming Alder Lake. The window is hard‑coded to 2560×1440.
15. **Hygiene.** The project isn't a git repo. `src/shaders/*.{vert,frag}` are stale and unused (the real shaders are string literals in `CockpitMeshRenderer.cpp`, and their UBO layouts differ). `build/` and about 300 MB of TGA screenshots sit in the tree. There are no tests.

---

## 2. Target architecture

```
src/
  app/        main.cpp, GameApp (state machine: Loading→Briefing→Flight⇄Paused→Debrief), CLI/config
  core/       MathTypes, Table1D/2D/3D (multilinear interp), Rng (seeded), Log, TripleBuffer
  env/        Atmosphere (ISA+dev), Wind + Dryden turbulence (MIL-F-8785C), Terrain (heightmap+query)
  sim/        SimWorld (owns all entities), SimThread (fixed 120 Hz, deterministic), Recorder/Replay
  fdm/        RigidBody6DOF (existing), AeroModel (table-driven), MassProperties, LandingGear, GroundContact
  systems/    Engine (F110/F100-class), FuelSystem, Hydraulics, Electrical, FLCS, Actuators, AirData
  avionics/   HudSymbology, Radar, Rwr, MfdPages, StandbyInstruments (reuse PhysicalInstruments)
  weapons/    Gun (M61-class), Ballistics, Missile (IR), Seeker, Countermeasures
  ai/         AIPilot (outputs stick/throttle only), BFM behaviours, skill profiles
  damage/     Hitboxes, ComponentDamage → FDM/system degradations, G-LOC model
  mission/    MissionLoader (JSON), Triggers/Objectives, Scoring → results.json
  input/      SDL3 joystick/gamepad/HOTAS, bindings, curves/deadzones, opentrack UDP head-tracking
  render/     GL backend, Cockpit, Hud, Mfd (render-to-texture), Terrain LOD, Models (glTF), Particles, Text
  audio/      SimAudio (extended)
data/         aircraft/f16c/{aero.json,engine.json,mass.json,flcs.json,hitboxes.json}, missions/, shaders/, models/
tests/        Catch2 unit + validation tests
tools/        trim/linearise CLI, NESC check-case runner, table converter
launcher/     Qt6 front end (extended)
```

**Threading model (replaces today's three ad‑hoc threads):**
- **Main/render thread.** SDL events and input sampling. It publishes `PilotInputFrame` through a `TripleBuffer` and renders an interpolated `WorldSnapshot`.
- **One sim thread at a fixed 120 Hz.** All aircraft run FDM (RK4) → FLCS → actuators → engine/systems (every 4th tick) → weapons and missiles (swept collisions) → AI → damage → mission triggers. It is fully deterministic: fixed dt, seeded RNG, no `-ffast-math`. That makes input‑recording replays and headless tests possible.
- **Audio thread.** It is fed through a `TripleBuffer<AudioTelemetry>` instead of a raw struct copy.
- Core pinning becomes optional (`--pin-cores`). It is no longer hard‑coded.

**Precision:** world positions stay `double` NED. Rendering is camera‑relative (floating origin), so there is no float jitter at long range.

---

## 3. Milestones

### M0. Foundation and hygiene (start here)
- `git init`, plus a `.gitignore` covering `build/`, `scratch/` and `*.tga`. Add `CMakePresets.json` with debug, release and asan presets.
- Remove `-march=alderlake`, `-ffast-math` and `-funroll-loops`. Use `-O2` with an optional `-DHARDDECK_NATIVE=ON`.
- Dependencies via FetchContent or system packages: SDL3, libepoxy (existing), nlohmann_json, cgltf, stb_image, Dear ImGui (debug and pause overlays), Catch2.
- Move shader strings out of `CockpitMeshRenderer.cpp` into `data/shaders/`. Load them at runtime and embed them in release builds. Delete the stale `src/shaders/`.
- Fix bugs 3–7 above now; they are small and independent.
- Add a `--headless --mission=X --duration=S --log=out.csv` mode for CI and validation.

### M1. Deterministic simulation core
- Create `sim/SimWorld` + `sim/SimThread`: one fixed 120 Hz loop. Move FCS, actuator and weapons logic out of `main.cpp`.
- Create `Aircraft` entity = `RigidBody6DOF` + `AeroModel` + `Engine` + `Systems` + `FLCS` + `Actuators` + `DamageState` + `WeaponStores`. The player and AI share one code path.
- Fix interpolation: the render thread interpolates `prev/curr` at `now − dt`.
- Input layer: SDL3 joystick/gamepad with axis mapping, deadzones, expo curves and a bindings file. Keep keyboard and mouse as a virtual stick for players without a HOTAS.
- Recorder: log `PilotInputFrame` per tick so a replay reproduces the flight bit‑for‑bit. This is also the regression‑test harness.

### M2. Accurate flight model (the core of "accurate")
- **Aero data:** NASA TP‑1538 (Nguyen et al., 1979) F‑16 wind‑tunnel tables, in the form packaged in Stevens & Lewis, *Aircraft Control and Simulation*. US‑government work, public domain. Covers CX/CZ/Cm(α, δe), Cl/Cn(α, β), damping derivatives vs α, aileron/rudder increments, LEF and speedbrake. Stored as JSON in `data/aircraft/f16c/aero.json` and evaluated with `core/Table2D/3D` multilinear interpolation. This replaces `RigidBody6DOF::computeAerodynamics`.
- **Mach effects:** the public tables are low‑speed. Add compressibility corrections (Prandtl‑Glauert on lift slope, transonic drag rise, Mach‑dependent `Cmα` shift). Calibrate them against public F‑16 performance (level max speed and E‑M sustained‑turn charts). **Document clearly** that above Mach 0.6 the model is estimated, not measured.
- **Mass properties:** fuel mass by tank, CG travel and inertia update. Stores (missiles) add mass and drag. The F‑16 is relaxed‑stability (neutral to slightly unstable), so CG position matters.
- **Engine:** Stevens & Lewis F100 thrust tables (idle, mil and max AB vs altitude and Mach) with the power‑lag model. Derive the cockpit RPM, FTIT, nozzle position, oil pressure and fuel flow from TSFC. Add a JFS start sequence, which fixes the cold‑and‑dark start.
- **FLCS:** an F‑16‑style law. Pitch is a blended g/AoA command with a ~25° AoA limiter and +9/−3 g limits. Roll is rate command with roll‑rate limiting at high AoA. Yaw has a damper and an aileron‑rudder interconnect. A MPO override lets the pilot get out of a deep stall. Actuators are 1st/2nd‑order with S&L rate limits (≈60/80/120 °/s), and those limits scale with hydraulic pressure (reuse `ElectricalHydraulicNetwork`).
- **Environment:** Dryden turbulence plus wind shear by altitude. Ground contact: landing‑gear spring‑damper struts, tyre friction, brakes and nosewheel steering. An impact beyond the gear limits is a crash.
- **Pilot physiology:** a G‑LOC/blackout model driven by g and g‑onset rate (the "Stoll curve" style approach), with tunnel‑vision and greyout post effects.
- **Air data:** compressible CAS, Rayleigh pitot above M1, and static‑port position error. Feeds the HUD and the standby gauges (reuse `PitotStaticSystem`).

### M3. Cockpit, HUD and MFDs
- **HUD** (`avionics/HudSymbology` + `render/Hud`): pitch ladder, flight‑path marker, CAS/altitude scales, heading tape, g/Mach/AoA, gun funnel (EEGS, with lead from computed time of flight, closure and gravity drop), missile seeker circle and diamond, target designator box and range bar. Rendered collimated on a combiner using the existing reflector‑sight shader technique.
- **Two MFDs**, rendered to texture: FCR (radar B‑scope), SMS (stores), HSD (top‑down situation display).
- **Standby instruments** reuse the existing needle and drum physics: standby ADI, ASI and altimeter. Also add engine, fuel and hydraulic gauges, and a caution/warning panel with a master caution. Remove the 32 fake dials.
- **Cockpit model:** move from procedural boxes to a glTF model loaded with cgltf. Keep a procedural fallback.
- **Head look:** mouse free‑look, padlock (snap view to target), and opentrack UDP input for TrackIR‑style head tracking on Linux.
- **Status (branch `m3/hud-cockpit`):** done: HUD (ladder, FPM, CAS/alt/heading scales, G/Mach/AoA, EEGS funnel, TD box) collimated on the combiner; standby ASI/ADI/altimeter, engine/fuel/hydraulic/DC gauges, caution panel with MASTER CAUTION/WARN; mouse free‑look. Still open: missile seeker symbology (with M4), MFDs, glTF cockpit, padlock, opentrack.

### M4. Weapons and sensors
- **Gun:** M61A1‑class, 6000 rpm, 511 rounds. Rounds spawn per tick with a sub‑tick time offset. Projectile drag uses a Mach‑dependent Cd table. Muzzle offset at the left wing root. Hits use swept segment‑vs‑hitbox collision.
  - **Status (branch `m4a/gun`):** done: moved to `src/weapons/`, 6000 rpm / 511 rounds, left wing root muzzle, sub-tick spawn, Mach-dependent Cd, swept segment-vs-box hits, HUD lead reticle from the lead solver.
- **IR missile (AIM‑9‑class):** seeker FOV and gimbal limit, lock tone in audio, uncaging. Proportional navigation (N≈4). Rocket motor thrust/time curve, drag, and a g limit that varies with speed and altitude. Proximity fuze, and a fragment kill probability against hitboxes.
- **Countermeasures:** flares that the seeker can be decoyed by, and chaff (used later for radar missiles).
- **Radar:** simplified. Detection range scales with target RCS and aspect, and there is ground clutter in look‑down. Modes: RWS and STT lock, plus ACM modes (boresight, vertical scan).
- **RWR** with threat symbols and audio.
- AIM‑120‑class active radar missile is **deferred to v1.1**.

### M5. AI and damage
- **`ai/AIPilot` flies the same `Aircraft` and FLCS.** It outputs stick, rudder and throttle only; it never sets position directly. BFM state machine:
  - Neutral merge
  - Offensive: lead, pure or lag pursuit, plus a gun‑tracking solution
  - Defensive: break turn, jink, missile defense (flares, beaming)
  - Energy management and bug‑out
- Skill profiles control reaction delay, aim error, g tolerance and how disciplined it is about energy. The AI also uses the radar/visual detection model, so it doesn't see through the airframe.
- **`damage/`:** hitboxes per component (engine, fuel tanks, L/R wing, horizontal tail, vertical tail, hyd A/B, cockpit). Damage feeds back into the physics:
  - Lift loss and rolling moment
  - Drag increase
  - Thrust loss or fire
  - Hydraulic pressure loss, which slows the actuators
  - Fuel leaks
- Catastrophic damage means destruction. The player can eject, which ends the mission.

### M6. World
- **Terrain:** heightmap‑based with CDLOD or geoclipmap LOD. Data is either procedural or a public DEM tile (Copernicus GLO‑30 / SRTM; check the attribution terms). It provides the collision query used by ground contact and missile/round impacts.
- **Visuals:** an airbase with a runway (for later takeoff/landing missions), improved sky and atmospheric scattering, and simple cloud layers.
- Replace the current infinite checkered plane in the world shader.

### M7. Game layer and launcher
- **Missions** (`data/missions/*.json`): player spawn and loadout, AI flights (type, skill, behavior), objectives (kill X, survive T, intercept before line), triggers, and weather/time of day. Ship 5–6 missions:
  - Gunnery range
  - 1v1 guns BFM
  - 1v1 with missiles
  - 2v2
  - Bomber intercept
  - Defensive survival
- **In‑sim (ImGui):** pause menu, restart, quit to launcher, and a debrief overlay. The sim writes `results.json` with kills, hits/shots, damage taken, time and score.
- **Qt launcher** (`launcher/LauncherWindow.cpp`):
  - Mission browser with briefing text
  - Loadout selection
  - Difficulty and realism toggles (G‑LOC, AI skill, fuel, invulnerability)
  - Graphics settings
  - Control bindings (link SDL3 into the launcher to enumerate HOTAS devices)
  - Results/history page that reads `results.json`
  - Launches with `harddeck --mission=… --config=~/.config/harddeck/settings.json`
- **XDG paths:** `~/.config/harddeck`, `~/.local/share/harddeck` (replays, results).

### M8. Polish and ship
- **Audio:** spatialised external sounds (other jets, missile launches, explosions) and the cockpit tone set (AIM‑9 growl/lock, RWR, "bitching Betty"‑style warnings synthesized procedurally, not sampled).
- **Performance:** GPU timers, and keep 144 Hz at 1440p on Mesa/Intel Xe (the current target hardware).
- **Packaging:** `install()` rules, an AppImage and a Flatpak manifest (SDL3 + Qt6 runtime), and a `.desktop` file.
- **CI:** GitHub Actions on Ubuntu to build, run the unit and validation tests, and run a headless mission smoke test.

---

## 4. Verification

| What | How |
|---|---|
| Atmosphere | Unit test against ISA‑1976 reference values at 0, 5, 11, 15, 20, 30 km (T, p, ρ, a within 0.1%) |
| Math and tables | Quaternion round‑trip, Euler extraction, multilinear interpolation at grid points and midpoints |
| **FDM correctness** | `tools/checkcase` runs the **NASA NESC 6‑DOF check‑cases** (NASA/TM‑2015‑218675, F‑16 subsonic cases) and compares time histories within the published tolerance bands. Separately, trim the aircraft with `tools/trim` and compare α, δe and throttle against **Stevens & Lewis trimmed F‑16 tables** |
| Linear modes | Linearise about trim. Check that the short‑period, phugoid, Dutch‑roll and roll‑mode eigenvalues match the S&L published values |
| FLCS | Step responses: g command, roll‑rate command, AoA limiter holds ≤ 25°, g limit holds ≤ 9 g in a full‑aft‑stick pull |
| Performance | Headless runs reproduce public figures within a documented tolerance: level max speed vs altitude, sustained turn rate at Mach 0.8 / sea level, climb rate |
| Ballistics | Time of flight and drop at 300/600/900 m vs published 20 mm data. A swept‑collision test fires at a 1000 m/s crossing target and must hit 100% |
| Missile | Scripted shots across the launch envelope. Verify Pk and the kinematic range trend vs launch altitude and speed |
| Determinism | Record a flight, replay it, and require the final state to match bit‑for‑bit; run this in CI |
| Game loop | Headless smoke test per mission (`--headless --mission=1v1_guns --ai-vs-ai --duration=300`) must finish without NaN or crash and write `results.json` |
| Manual | Fly each mission with a HOTAS and with mouse/keyboard. Use the existing `--screenshot`/`--exit-after` flags for visual regression captures |

---

## 5. Order of work and first concrete steps
1. M0 (hygiene + bug fixes 3–7) → M1 (sim thread, entities, input, replay). Every later milestone depends on a deterministic core.
2. M2 FDM with the check‑case harness built **before** tuning, so accuracy is measured rather than eyeballed.
3. M3 → M4 → M5 can partly overlap once `Aircraft` exists. M6 terrain can run in parallel with M4/M5.
4. M7 game layer and launcher, then M8 ship.

Critical files touched first: `CMakeLists.txt`, `src/main.cpp` (shrinks to bootstrap), `src/core/RingBuffer.hpp` (interpolator fix), `src/core/RigidBody6DOF.{hpp,cpp}` (aero extraction, variable mass), `src/combat/WeaponsSystem.cpp` (moves to `weapons/`, swept collisions), `src/systems/PhysicalInstruments.cpp` (bug fixes, standby role), `src/render/CockpitMeshRenderer.cpp` (split into Cockpit/Hud/Mfd/World renderers, shaders moved out), `launcher/LauncherWindow.cpp`.
