# CPS511 Assignment 2 — Drone Package Delivery

## Build Instructions
Ensure that the following are installed on your system:
- **CMake** (v3.21+)
- **C++17 Compiler** (Clang, GCC, etc.)
- **Raylib**

If on Mac, CMake and Raylib can be installed with `brew install cmake raylib`.

The CMake file in this project expects all source and header files inside the `/src/` directory:
```text
.
├── CMakeLists.txt
└── src/
    ├── shaders/
    │   ├── laser.h
    │   ├── lighting.h
    │   └── shadow_depth.h
    └── (.cpp / .h files)
```

Create and enter a `/build/` directory:
```bash
mkdir -p build && cd build
```

Generate the build files:
```bash
cmake ..
```

Compile the executable:
```bash
cmake --build .
```

Run the compiled program:
```bash
./RaylibGame
```

*(Note that all textures are generated procedurally at startup, so no external image assets are required.)*

## What Works
- **Scene Construction:** 64x64 environment with a tarmac package yard, warehouse, road/field separating the tarmac from the neighborhood, perimeter treeline, and 8 flat-roofed houses for deliveries.
- **Manual Tarmac Mesh & UVs:** Subdivided 13x7 quad grid built explicitly in C++ (`src/tarmac.h`) with loop-assigned vertices, upward normals, triangle indices, continuous UVs, and a repeating shader-sampled asphalt texture.
- **Texture Mapping & Lighting:** Repeating tarmac asphalt texture, 6 textured rectangular packages with distinct dimensions and readable address labels (`R1`, `G1`, `B1`, `Y1`, `Y2`, `G2`), and 2 manually UV-mapped drone chassis faces (`D-01` top plate and `CAUTION` rear plate) blended with point-light and spotlight shading.
- **Collision Detection:** Unified upright OBB collision checks across the ground plane, house roofs and sides, yard walls, warehouse, treeline, in-world monitor, and packages. Uses a 3-part drone collider (upper deck + left/right claws) against packages so open jaws can straddle a box while closed or off-center approaches stop on contact. Carried packages also collide with the world, and gripper opening is clamped to min/max and contact limits.
- **Pickup, Carry, and Roof Delivery:** Coarse open-jaw detection highlights a package in **RED** inside the pickup camera view. Pressing `G` runs an automatic grab (centers over package, aligns yaw, descends, closes jaws to contact, attaches package, and flips the outline to **GREEN**). Carried packages follow the drone's position, yaw, pitch, and roll. Pressing `V` over a house roof from at least the minimum release height drops the package straight down at constant speed onto the roof surface.
- **Dual Cameras & Inset Viewport:** Main third-person chase camera paired with a live downward orthographic pickup camera rendered via `RenderTexture2D` into a bordered, labeled top-left inset viewport with a foldable controls panel. Both views render the same scene geometry.
- **GLSL Fragment-Shader Laser Scanner:** Pressing `L` while a package is detected runs a 2.5-second left-to-right animated red laser band (bright white core with quadratic red glow) generated per-fragment in `src/shaders/laser.h` with explicit top-face normal, package-top bounds, and moving-band checks. Cancels immediately if the drone leaves the valid detected state.
- **Bonus — Randomly Oriented Packages:** Packages spawn at varied yaw angles; auto-grab automatically rotates the drone to the nearest aligned orientation, and the laser scanner sweeps cleanly across the rotated package top.
- **Bonus — In-World Monitor Display:** A 3D monitor stand beside the tarmac road displays the live downward orthographic pickup camera feed directly on an in-world screen quad.

## Controls

**Flight & Gripper**
- **W / S:** Move Forward / Backward (relative to drone yaw)
- **A / D:** Move Left / Right (relative to drone yaw)
- **R / F:** Ascend / Descend
- **Q / E:** Yaw Left / Right
- **Z / X:** Widen / Narrow Gripper
- **L:** Start Laser Scan on Detected Package (RED outline)
- **G:** Auto-Grab Detected Package (RED -> GREEN outline)
- **V:** Drop Carried Package onto House Roof
- **Spacebar:** Turn Drone Rotors On / Off
- **F1 / Home:** Reset Drone to Tarmac Spawn Pad
- **Esc:** Exit

**Environment & Debug Toggles**
- **H:** Fold / Unfold Controls Drawer
- **N:** Switch Between Daytime and Nighttime Scenes
- **M:** Toggle On-Drone Spotlight
- **B:** Toggle OBB Collision & Tarmac Mesh Wireframes

## Known Limitations
- **Ground-Plane Shadows Only:** Planar projection shadows only project onto the `y = 0` ground plane, so objects do not cast shadows onto house roofs or other elevated surfaces.
- **Unsmoothed Yaw:** Yaw rotation responds directly to key input without angular acceleration/smoothing like horizontal flight.