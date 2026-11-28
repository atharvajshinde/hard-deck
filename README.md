# Hard Deck

Single-player F-16-class combat flight game for Linux. C++20, SDL3, OpenGL 4.5, Qt6 launcher.
120 Hz deterministic 6-DOF flight model, cockpit with HUD and steam-gauge instruments.

![Cockpit](docs/screenshot.png)

## Build

Dependencies: CMake 3.24+, Ninja, a C++20 compiler, SDL3, libepoxy, OpenGL, and Qt6 Widgets (launcher only).
nlohmann_json and Catch2 are found on the system or fetched by CMake.

```sh
cmake --preset release            # also: debug, native (-march=native), asan
cmake --build --preset release
ctest --preset release
```

Without Qt6: `cmake --preset release -DHARDDECK_BUILD_LAUNCHER=OFF`.
If SDL3 is installed in a non-standard prefix, add `-DCMAKE_PREFIX_PATH=/path/to/prefix`.

## Run

```sh
./build/release/harddeck_launcher                 # mission browser
./build/release/harddeck                          # fly directly
./build/release/harddeck --help                   # all options
./build/release/harddeck --perf                   # GPU/CPU frame times in title bar and stdout
./build/release/harddeck --headless --duration=120 --log=out.csv   # deterministic, no window
SDL_VIDEO_DRIVER=offscreen ./build/release/harddeck --exit-after=300 --screenshot=shot.tga
```

## Controls (defaults)

| Action | Keyboard / mouse | Gamepad | Stick |
|---|---|---|---|
| Pitch / roll / yaw | W,S / A,D / Q,E, or mouse | left stick / right stick X | axes 1 / 0 / 3 |
| Throttle | Up, Down, mouse wheel | D-pad | axis 2 |
| Trim nose up/down | ], [ (Backspace resets) | | hat down/up |
| Fire gun | Space, left mouse | button 10 | button 0 |
| Release weapon / step / reset | Return / - / R | 9 / 0 | 1 / 2 |
| Starter | J | | |
| Gear / wheel brakes | G / B | | |
| SAS / auto-level | F / Z (or right mouse) | | |
| Cage horizon | C | | |
| HUD toggle | H | | |
| Mouse mode (stick/look) | Tab | | |
| Centre view | V, middle mouse | | |
| Pause / quit | P / Escape | button 6 (pause) | |

Bindings live in `src/input/InputBindings.cpp` (`defaultBindingsJson`) and can be overridden by a JSON file.

## Install and packaging

```sh
cmake --install build/release --prefix ~/.local
```

installs `bin/harddeck`, `bin/harddeck_launcher`, `share/harddeck/data`, the desktop entry, icon and metainfo.
Data is found via `$HARDDECK_DATA`, then `<exe>/../share/harddeck/data`, then the source tree.

- AppImage: `packaging/appimage/build-appimage.sh` (needs Qt6 dev packages; downloads linuxdeploy).
- Flatpak: `flatpak-builder --user --install --force-clean build-dir packaging/flatpak/io.github.atharvajshinde.HardDeck.yml`
  (source checksums in the manifest are placeholders to fill in).

## Layout and design notes

See `docs/ROADMAP.md` for the architecture and milestone plan.
