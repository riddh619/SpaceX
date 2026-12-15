# 3D Autonomous Spacecraft Docking Simulator

An interactive 3D Computer Graphics simulation built with **C++**, **OpenGL (Fixed-Function Pipeline)**, **GLU**, and **FreeGLUT/GLUT**, designed for college Computer Graphics practical demonstrations and compatible with **Code::Blocks** on Windows.

---

## 1. Project Overview

The simulation models an autonomous spacecraft approaching, aligning with, and docking onto an orbital space station in deep space.

### Computer Graphics Concepts Demonstrated
- **3D Coordinate Transformations**: `glTranslatef`, `glRotatef`, and `glScalef` with nested matrix stack (`glPushMatrix` / `glPopMatrix`).
- **Hierarchical 3D Modeling**:
  - **Space Station**: Pressurized cylindrical habitat module, structural reinforcement rings, central hub sphere, transverse modules, dorsal observation cupola with communications dish & blinking strobe, ventral gold-foil power module, thermal radiator fins, dual-wing photovoltaic solar arrays with truss bracing, and a capture docking port with alignment petals and status LEDs.
  - **Spacecraft**: Cylindrical fuselage with thermal belly shield, tapered crew nose cone, cockpit canopy, forward docking collar ring, swept delta wings with wingtip navigation lights, dorsal vertical stabilizer, 4-quadrant RCS thruster pods with animated reaction-control plumes, and rear engine bell with throttle-scaled plasma exhaust glow.
  - **Space Environment**: Randomized 3D starfield (650 stars with varied sizes and spectral tints), a distant ringed planet with atmospheric rim & moon, and a sun disk aligned with the directional light source.
- **Autonomous State-Based Control & Physics**: Frame-rate-independent delta-time (`dt`) simulation implementing proportional velocity steering, corridor alignment, final deceleration, proximity capture detection, and misalignment/collision abort handling.
- **Lighting & Materials**: Dual-light OpenGL illumination (`GL_LIGHT0` warm directional sunlight + `GL_LIGHT1` cool planetary bounce fill), `GL_SMOOTH` shading, specular highlights, emissive beacons, and alpha-blended thruster plumes.
- **Multi-Camera System & 2D HUD**: Perspective projection (`gluPerspective`), `gluLookAt` camera modes, and an orthographic (`gluOrtho2D`) telemetry HUD with OpenGL bitmap fonts.

---

## 2. Project Structure

```text
SpacecraftDockingSimulator/
├── main.cpp      # Complete self-contained C++ / OpenGL / FreeGLUT simulator
└── README.md     # Documentation, controls, and Code::Blocks build instructions
```

---

## 3. Autonomous Docking Sequence

| State | Description |
| :--- | :--- |
| **1. INITIALIZATION** | Spacecraft spawns offset from the docking corridor (`(14, 6, 44)`) with initial attitude misalignment (`yaw=32°`, `pitch=-14°`, `roll=22°`). Press `SPACE` to launch. |
| **2. APPROACH** | Spacecraft accelerates smoothly toward the corridor staging point `(0, 0, 22)` using delta-time velocity interpolation. |
| **3. ALIGNMENT** | Enters the staging zone, zeroes lateral/vertical offsets (`XY → 0`), and fires side RCS thrusters to align `yaw`, `pitch`, and `roll` to `0°` facing the docking port (`-Z`). |
| **4. FINAL APPROACH** | Decelerates smoothly from `2.2` down to `0.55` units/sec while maintaining tight centerline and attitude lock. |
| **5. DOCKED** | Proximity capture triggers within `0.22` units of the docking collar (`(0, 0, 6.5)`). Thrusters cut off, capture ring LEDs turn green, and **`SUCCESSFUL DOCKING COMPLETE`** is displayed. |
| **ABORTED (Safety)** | If the spacecraft enters close proximity (`< 4.2` units) with excessive misalignment or risks hull/solar collision, docking aborts immediately with a red warning banner. Press `F` mid-flight to test this condition. |

---

## 4. Controls

| Key | Action |
| :--- | :--- |
| `SPACE` | Start / Pause autonomous docking |
| `R` | Reset complete simulation to Initialization |
| `1` | **Default Overview Camera** (entire station & spacecraft) |
| `2` | **Spacecraft Follow Camera** (smooth chase view) |
| `3` | **Docking Close-Up Camera** (station port close-up) |
| `4` | **Free Camera Mode** (interactive exploration) |
| `Arrow Keys` | Rotate Free Camera (Yaw / Pitch) |
| `W` / `S` | Move Free Camera Forward / Backward |
| `A` / `D` | Strafe Free Camera Left / Right |
| `Q` / `E` | Move Free Camera Down / Up |
| `+` / `-` | Increase / Decrease simulation speed (`0.25x` – `4.0x`) |
| `F` | Inject guidance/RCS fault (demonstrates proximity Abort) |
| `G` | Toggle approach corridor visual guides |
| `H` | Show / Hide on-screen controls panel |
| `ESC` | Exit application |

---

## 5. Dependencies & Windows Installation Guide

To build and run this project on Windows with **Code::Blocks**, you need:
1. **Code::Blocks IDE with MinGW-w64** (C++ compiler `g++`).
2. **FreeGLUT** development package for MinGW (headers, `.a` import library, and `freeglut.dll`).
3. **Windows OpenGL & GLU system libraries** (`opengl32` and `glu32`, included with Windows / MinGW).

### Step A: Install Code::Blocks with MinGW
1. Download `codeblocks-20.03mingw-setup.exe` (make sure the filename includes **`mingw`**) from the official Code::Blocks downloads page:  
   https://www.codeblocks.org/downloads/binaries/
2. Run the installer with default options (installs to `C:\Program Files\CodeBlocks` with `MinGW` bundled).

### Step B: Install FreeGLUT for MinGW
1. Download the **FreeGLUT MinGW package** (Martin Payne's Windows build, e.g., `freeglut-MinGW-3.x.x-x.mp.zip`) from:  
   https://www.transmissionzero.co.uk/software/freeglut-devel/
2. Extract the archive (for example to `C:\freeglut`). Inside you will find:
   - `include\GL\` (`freeglut.h`, `freeglut_ext.h`, `freeglut_std.h`, `glut.h`)
   - `lib\` (and `lib\x64\` for 64-bit MinGW) containing `libfreeglut.a`
   - `bin\` (and `bin\x64\` for 64-bit MinGW) containing `freeglut.dll`
3. Match your MinGW architecture (**64-bit** if using Code::Blocks 20.03's bundled 64-bit MinGW; **32-bit** if using an older 32-bit MinGW):
   - Copy `bin\x64\freeglut.dll` (or `bin\freeglut.dll` for 32-bit) into the same folder where your compiled `.exe` is generated (e.g., `bin\Debug\` and `bin\Release\`), **or** into `C:\Windows\System32\`.

---

## 6. Code::Blocks Build Configuration

1. Open **Code::Blocks** → **File** → **New** → **Project...** → **Empty project** (or **Console application** → **C++**).
2. Name the project `SpacecraftDockingSimulator` and place it in this folder.
3. Right-click the project → **Add files...** → select `main.cpp`.
4. Go to **Project** → **Build options...** (select the top-level project name on the left so settings apply to both Debug & Release):
   - **Search directories → Compiler**:
     ```text
     C:\freeglut\include
     ```
   - **Search directories → Linker**:
     - For 64-bit MinGW (Code::Blocks 20.03 default):
       ```text
       C:\freeglut\lib\x64
       ```
     - For 32-bit MinGW:
       ```text
       C:\freeglut\lib
       ```
   - **Linker settings → Link libraries** (add in this exact order):
     ```text
     freeglut
     opengl32
     glu32
     winmm
     gdi32
     ```
5. Ensure `freeglut.dll` (matching 64-bit or 32-bit) is placed beside the compiled `.exe` (or in `C:\Windows\System32`).
6. Press **`F9`** (**Build and Run**) in Code::Blocks!

---

## 7. Command-Line Build Instructions (Alternative)

### Windows (MinGW-w64 `g++`)
```powershell
g++ -O2 -Wall -Wextra -std=c++11 -static-libgcc -static-libstdc++ -mwindows main.cpp -IC:\freeglut\include -LC:\freeglut\lib -lfreeglut -lopengl32 -lglu32 -lwinmm -lgdi32 -o SpacecraftDockingSimulator.exe
```
*(Ensure `libfreeglut.dll`—or `freeglut.dll` if using a prebuilt binary archive—is in the same directory as `SpacecraftDockingSimulator.exe` before running `.\SpacecraftDockingSimulator.exe`.)*

### Linux (GCC + `freeglut3-dev`)
```bash
sudo apt-get install freeglut3-dev build-essential
g++ -O2 -Wall -std=c++11 main.cpp -lglut -lGLU -lGL -lm -o SpacecraftDockingSimulator
./SpacecraftDockingSimulator
```

---

## 8. Troubleshooting Common Build Issues

- **`GL/freeglut.h: No such file or directory`**: Verify `C:\freeglut\include` is added under *Project → Build options → Search directories → Compiler*.
- **`undefined reference to __imp_glutInit` or `cannot find -lfreeglut`**: Ensure `C:\freeglut\lib\x64` (for 64-bit MinGW) or `C:\freeglut\lib` (for 32-bit MinGW) matches your compiler's architecture.
- **`The code execution cannot proceed because freeglut.dll was not found`**: Copy the matching `freeglut.dll` into the same directory as the `.exe`.
- **Application crashes with `0xc000007b`**: Architecture mismatch between 32-bit and 64-bit `freeglut.dll` / `libfreeglut.a`. Use `lib\x64` + `bin\x64\freeglut.dll` for 64-bit MinGW.
