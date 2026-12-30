# KSE Aero — 3D Aerodynamic Studio

![KSE Aero — Falcon 3D Winglet UAV Cruise Aerodynamics, Pressure Contours, Isolines, 3D Section Hedgehog, Vortex Wake, and Polar Studio](.github/screenshots/hero_falcon_studio.png)

**KSE Aero** (`kse-aero` / `kse-aero.exe`) is a cross-platform desktop 3D aerodynamic modeling, flow-solving, and hardware-accelerated post-processing studio written in pure Rust (`eframe` / `egui`, OpenGL 3.3 `glow`, `egui_plot`, `rust_xlsxwriter`).

Designed for aircraft and UAV engineers, researchers, and students, **KSE Aero** provides an end-to-end 60 FPS interactive environment to build and inspect 3D multi-element aircraft meshes, cut and deflect high-lift flaps and control surfaces with live sliders, solve compressible potential + integral boundary-layer polars, slice 3D surface-normal pressure distributions, and export publication-grade charts, CAD surfaces, and native Excel workbooks from a single standalone binary.

---

## Core Capabilities at a Glance

| Engineering Domain | Capabilities in **KSE Aero** |
| :--- | :--- |
| **3D Parametric Geometry, 2D Airfoil Studio & High-Lift Design** | • **Visual `3D Geometry` Studio & Blended Winglet Wizard:** create a cambered 3D wing from scratch, edit wing/tail/fin planform sections `(Airfoil NP, X_le, Y_le, Z_le, Chord, Twist Fi)` and panel density `(|NU|, NI)` live at 60 FPS, add lifting surfaces (Wing, H-Tail, V-Fin), and attach smooth 5-station canted blended winglets in one click<br>• **Interactive `2D Airfoils` Studio:** import/export standard UIUC Selig & Lednicer `.dat` airfoils, generate NACA 4-digit profiles, and edit multi-point contours (`Ctrl+Click`, `Shift+Drag` marquee, `Shift` axis lock, Laplacian fairing, 64-step Undo/Redo) with live 60 FPS 3D aircraft mesh updates<br>• **Interactive `Flaps & Controls` Builder:** cut any spanwise bay `[Z1..Z2%]` and deflect **Plain Flaps, Single-Slotted Flaps (with shroud cove, Venturi slot gap & overlap), Differential Ailerons (`MX` roll), Elevators, Rudders, and Leading-Edge Slats** live in 3D without manual text editing |
| **3D Panel-Vortex, ISA Atmosphere, Wake Rollup & Streamlines** | • Compressible Prandtl-Glauert 3D panel-vortex solver with Kutta trailing-edge enforcement, wing-body bound-vorticity carry-through, ground-effect image plane (`ekR = 1`), 1-click **nonlinear 3D free-vortex wake rollup (`neL = 1`)**, off-body velocity probes, and **1-click 3D streamline rakes (`lnT = 1`)**<br>• Visual **`Flight & Physics` Tab** with built-in **ICAO ISA Standard Atmosphere Calculator** (`H, M/V -> ρ, a, q_inf, Re`), **4-axis sweep generator** (`α`, `β`, `M` with auto-ISA `Re`, `H_ekr`), editable regime table, reference dimensions `(Sk, Bk, Lk, CG)`, and three closure modes: **Viscous Hybrid `BLAYER`**, **Viscous Smooth (`Thwaites / Head`)**, and **Inviscid Potential Flow** |
| **OpenGL 3.3 Volumetric Visualization & 3D Section Slicer** | • Crease-aware **Smooth Gouraud Vertex Normals (`55°`)** + **Blinn-Phong 3D Studio Lighting** revealing true airfoil camber, leading-edge thickness, and fuselage curvature<br>• **15 Surface & Strip Scalar Fields**, 7 built-in scientific & aerodynamic colormaps, interactive **`BORDER` color-stop editor** (`.cfg`), GPU anti-aliased **surface isolines**, monotonic **B&W Grayscale Print Mode**, 3D HUD panel numbers/values, and ray-cast **`Panel Info`** picking<br>• Synchronized **`Z / X / Y = const` 3D Cutting Planes** with outward **surface-normal `-Cp` pressure hedgehogs** and inline sliders directly alongside the 3D viewport and 2D slice chart |
| **Static Stability, Structural Wing Loads & CAE Exports** | • **Instant Static Stability & Live CG Slider:** computes lift slope `dCY/dα`, neutral point `X_F`, static margin `% MAC`, longitudinal trim `(α_trim, CY_trim)`, `K_max`, lateral derivatives `(CZ_β, MX_β, MY_β)`, and re-projects `MZ(α)` live in `<0.1 ms` as you drag `CG Xc` without re-solving<br>• **Spanwise Structural Beam Integrator:** converts `NBL` strip loads into physical running load `q_y(z)` [N/m], shear `Q_y(z)` [N], bending moment `M_bend(z)` [N·m], and torsion `M_tors(z)` [N·m] about a chosen spar elastic axis `x_EA/c`<br>• **Multi-Run Polar Studio & CAD/FEA Exports:** 13 interactive 2D charts (`α`, `β`, `M`, `H_ekr`, spanwise, structural, chordwise, 3D section), 3-way **`Global Polar | Strip Loads (NBL) | Structural Loads`** table, native **Excel `.xlsx`** (4 sheets + embedded charts), **binary `.STL`** 3D CAD surface, **ANSYS `External Data` Pressure `.CSV` (Pa)**, AutoCAD `.DXF`, `.ou` / `res`, `.geo` / `.dat`, `.pel`, and `.PNG` / Clipboard renders |

---

## System Architecture & Dataflow

```mermaid
flowchart LR
    subgraph Input["1. Input & Interactive Design"]
        A1["3D Model Deck (.in)"]
        A2["Solver Report (.ou)"]
        A3["3D Meshes & Palettes\n(.geo, .dat, .3dr, .3do, .cfg)"]
        A4["2D Airfoil Studio (.dat & NACA)\n+ Flaps & Controls 3D Builder\n+ Regimes & Physics (neL=1, ekR=1)"]
    end

    subgraph Engine["2. Mesh, Solver & Analysis Core"]
        B1["3D Panel Mesh Assembler\n(Wings, Fuselage, ICO Junctions, Nacelles, Jets, Wake)"]
        B2["3D Panel-Vortex & Boundary-Layer Solver\n(Viscous BLAYER / Smooth Integral / Inviscid)"]
        B3["15-Field Scalar Post-Processor,\n3D Section Slicer & Mesh Quality Inspector"]
    end

    subgraph Output["3. Visualization & Engineering Outputs"]
        C1["OpenGL 3.3 3D Viewport\n(Gouraud Shading, Isolines, Cp Hedgehog, Overlays)"]
        C2["Multi-Mach 2D Polar Studio\n& Spanwise / Chordwise Charts"]
        C3["Exports: .xlsx, .csv, TSV, .stl, ANSYS .csv,\n.in, .ou, res, .geo, .dat, .dxf, .pel, .png"]
    end

    A1 --> A4
    A4 <-->|"Live 60 FPS Mesh & .in Deck Sync"| B1
    A1 --> B1
    B1 --> B2
    A2 --> B3
    A3 --> B3
    B2 --> B3
    B3 --> C1
    B3 --> C2
    B3 --> C3
```

---

## Coordinate System & Aerodynamic Sign Conventions

- **Aircraft Body Axes `(X, Y, Z)`:**
  - **`+X`** — longitudinal axis pointing **downstream / aft** (from nose / leading edge toward tail / trailing edge).
  - **`+Y`** — normal axis pointing **upward** (perpendicular to the horizontal reference plane).
  - **`+Z`** — lateral spanwise axis pointing **starboard / right wingtip** (`Z = 0` is the aircraft plane of symmetry; `-Z` is port / left wingtip).
- **Force & Moment Normalization:**
  - **Body-axis coefficients:** `(CX, CY, CZ, MX, MY, MZ)` normalized by freestream dynamic pressure `q_inf`, reference wing area `Sk`, mean aerodynamic chord `Bk` (for pitching moment `MZ` and Reynolds number `Re`), and reference wingspan `Lk` (for rolling moment `MX` and yawing moment `MY`) about the moment reference center `(Xc, Yc, Zc)`.
  - **Wind-axis & performance coefficients:** `(CXV, CYV, CZV, MXV, MYV, MZV)`, viscous skin-friction drag `CX_TREN`, compressibility/profile drag `CX_SK-Y`, total drag `CX_TOT`, Trefftz-plane induced drag `CXIND`, effective aspect ratio `LAMBDAEF`, and aerodynamic lift-to-drag efficiency `K (L/D)`.
- **Control-Surface Deflection Sign Conventions (`angle` in degrees):**
  - **Plain & Single-Slotted Flaps / Elevators:** `angle > 0` rotates the trailing edge **downward (`-Y`)**, increasing camber and lift (`+dCY`).
  - **Differential Ailerons:** `angle > 0` deflects the **starboard (`+Z`) aileron trailing-edge down (`+angle`)** and the **port (`-Z`) aileron trailing-edge up (`-angle`)**, computing full-span asymmetric rolling moment `MX` and yawing moment `MY`.
  - **Vertical Fin Rudder:** deflects the trailing edge laterally (`+/-Z`) on a full-span 3D mesh to compute side force `CZ` and yawing moment `MY`.
  - **Leading-Edge Droop / Slat:** `angle > 0` droops the leading-edge nose **downward (`-Y`)** to delay leading-edge stall.

---

## Step-by-Step User Guide: How to Work with KSE Aero

### 1. Launching the Studio & Opening Models

When launched without command-line arguments, **KSE Aero** opens a clean empty 3D workspace with a centered Quick-Start Welcome Card:

1. **Launch the Flagship Showcase or Start from Scratch:**
   - Click **`Falcon 3D UAV Showcase`** (on the Welcome Card or **`File -> Falcon 3D UAV Showcase`**) to load and solve the 5-element **Falcon 3D Winglet UAV** (sculpted fuselage with `ICO` cutout, supercritical main wing, 5-station blended canted winglet, horizontal tail, and vertical fin) with carved `+14°` single-slotted takeoff flaps (reversible to clean in 1 click), 18 GPU `Cp` isolines, a dual-element 3D cutting-plane pressure hedgehog, vortex wake sheets, 3D wingtip streamlines (`lnT`), and an 8-regime polar with live stability & CG readout.
   - Click **`New Parametric 3D Wing`** (on the Welcome Card or **`File -> New Parametric 3D Wing`**) to create a clean cambered 3D wing from scratch inside the **`3D Geometry`** studio and edit its planform, panel density, or winglets live at 60 FPS.
2. **Open Your Own Files:**
   - Click **`Open...` (`Ctrl+O`)** to use the non-blocking system file dialog, **`File -> Built-in File Browser...` (`Ctrl+Shift+O`)** for the cross-platform File Browser (with quick directory bookmarks, extension filters, and recent-folder navigation), or **drag and drop** any `.in`, `.ou`, `.geo`, `.dat`, `.3dr`, `.3do`, or `.cfg` file directly onto the 3D viewport.
   - Both **UTF-8** and **Windows-1251** text encodings are recognized automatically.
3. **Manage the Active Workspace:**
   - Use **`File -> Reload Current File` (`Ctrl+R`)** to re-read an externally modified file from disk, **`File -> New / Close Model` (`Ctrl+W`)** to clear the scene, and **`File -> Exit` (`Ctrl+Q`)** to quit.

---

### 2. Navigating the 3D Viewport & Inspecting Surface Panels

- **Camera Manipulation:**
  - **Orbit:** `Left Mouse Drag`
  - **Pan:** `Right Mouse Drag`, `Middle Mouse Drag`, or `Shift + Left Mouse Drag`
  - **Zoom:** `Mouse Wheel`
  - **Auto-Fit to Viewport:** `Double Left Click` or press **`F`** (or click `Fit` in the top toolbar)
- **Standard Engineering Views & Projection:**
  - Click **`Iso`**, **`Top`**, **`Side`**, **`Front`**, or **`Rear`** in the top toolbar (or **`View -> Camera Presets`**, including `Bottom`), toggle **`Persp / Ortho` (`O`)** for true orthographic technical drawings, or open **`View -> Set User View Angles...`** to enter exact `(Roll, Yaw, Pitch)` Euler angles in degrees.
- **3D Visual Layers (Left Sidebar & `View` Menu):**
  - Core everyday controls are immediately visible: **`Shaded Surface`**, **`Smooth Gouraud Shading`**, **`Panel Wireframe` (`W`)**, **`Mirror Z = 0`**, **`Vortex Wake`**, and **`3D Lighting` (`L`)**, plus model-specific physics layers (**`Streamlines`**, **`Field Velocity Probes`**, **`Propeller Slipstreams`**, **`Ground Plane`**) whenever present in the loaded model.
  - Expand **`Advanced Overlays`** in the sidebar (or use the **`View`** menu) for **`Surface Velocity Vectors`**, **`Panel Normals`**, **`Axes & CG Marker`**, **`3D Panel Numbers`**, and **`3D Panel Values`**, plus per-component **`Elements`** visibility checkboxes.
  - Switch between **`Dark`** studio mode, **`White`** report mode (`#FFFFFF`), or any custom RGB background color.
- **Ray-Cast Panel Inspection (`Panel Info`):**
  - **Left-click any panel** on the 3D aircraft (or its mirrored half) to highlight it in gold, jump the 2D chordwise `-Cp(x/c)` chart to that wing strip, and read exact coordinates, area, outward normal, `Cp`, `|V|`, `(U, V, W)`, and boundary-condition residual `Vn` in the left sidebar.

---

### 3. Cutting & Deflecting Flaps, Slotted Flaps, Ailerons & Control Surfaces

![KSE Aero — Interactive 3D Flaps & Controls Builder on the Falcon 3D UAV (Single-Slotted Flaps +28 deg & Differential Ailerons +/-20 deg)](.github/screenshots/falcon_flaps_ailerons.png)

Open the parametric control-surface designer via the **`Flaps & Controls`** tab in the bottom dock (or **`Tools -> High-Lift & Control Surfaces (Flaps / Ailerons)...`**):

1. **Select the Target Surface:** pick any lifting element from **`Target Surface`** (main wing, outboard wing panel, horizontal stabilizer, V-tail, canard, or vertical fin `[FIN / Vertical]`). By default, KSE Aero automatically selects the aircraft's largest main wing.
2. **Choose a Device Type or One-Click Preset:**
   - **`Plain Flap / Elevator / Rudder`** — smooth hinged trailing-edge deflection (`10..45%` chord, `-35°..+45°`). Selecting a vertical fin automatically switches to **Rudder Mode** for lateral yaw analysis (`CZ`, `MY`).
   - **`Single-Slotted Flap (Cove + Slot)`** — carves a lower-surface shroud cove into the main wing bay and inserts a separate cambered slotted-flap element with its own Kutta condition, wake sheet, and dedicated **`Venturi Slot Gap (% c)`** and **`Shroud Overlap (% c)`** sliders.
   - **`Differential Ailerons (Roll Control)`** — automatically builds a full-span asymmetric 3D mesh (`+angle` TE-down on starboard `+Z`, `-angle` TE-up on port `-Z`) so the solver computes exact aerodynamic rolling moment **`MX(roll)`** and adverse yaw `MY`.
   - **`Leading-Edge Droop / Slat`** — hinges the forward leading-edge nose downward while keeping the aft wing box seamlessly aligned with adjacent clean bays.
   - Or click **`Takeoff Flap +20°`**, **`Landing Slotted +32°`**, **`Roll Ailerons +20°/-20°`**, or **`LE Slat +22°`** for instant engineering presets.
3. **Preview at 60 FPS, Compare & Stack Multiple Devices:**
   - Drag **`Span Start Z1`**, **`Span End Z2`**, **`Chord cf/c`**, and **`Flap Angle`** — the 3D mesh cuts and rotates live at 60 FPS while protecting any inboard fuselage `ICO` wing-root junction and locking clean reference dimensions `(Sk, Bk, Lk)`.
   - Click **`Pin Clean Baseline Wireframe`** to overlay the undeflected aircraft in cyan wireframe for direct 3D geometric comparison.
   - Click **`Commit & Add Another Device`** to bake the current control surface into the model and add a second, third, or fourth device (e.g., inboard slotted flaps + outboard differential ailerons + horizontal-tail elevator + vertical-fin rudder).
   - Click **`Solve Deflected Model`** to compute the full 3D pressure field, lift increment `dCY`, and rolling moment `MX`, or **`Reset to Clean Model`** to restore the original geometry.
   - Every modification automatically updates the fixed-column `.in` deck in the **`.in Editor`**. Pressing **`Ctrl+S`** on a modified disk-loaded `.in` file automatically opens `Save As...` pre-filled with `<name>_modified.in` so original reference files are never overwritten by mistake.

---

### 3b. Designing & Editing Profiles in the `2D Airfoils` Studio

![KSE Aero — Interactive 2D Airfoils Studio (NASA SC(2)-0714 Supercritical Airfoil, Multi-Point Editing, UIUC .dat Import/Export & Live 3D Free-Wake Wing)](.github/screenshots/airfoil_studio_tab.png)

Open **`2D Airfoils`** in the bottom dock (or **`Tools -> 2D Airfoil Studio (.dat & NACA)...`**) to create or sculpt any `IT = 0` airfoil section with live 60 FPS updates on the 3D aircraft mesh:

- **UIUC `.dat` Import & Export:** click **`Import .dat...`** to load standard UIUC **Selig** (single-loop) or **Lednicer** (two-block) `.dat` airfoil files, or **`Export .dat...`** to save any edited profile in standard Selig `.dat` format.
- **Parametric NACA 4-Digit Generator:** adjust **`Camber M%`**, **`Pos P%`**, **`Thickness T%`**, and **`Points/side`** to generate or add new closed-TE NACA airfoils (`+ New` or `Replace Active Airfoil with NACA`).
- **Precision Multi-Point Editing & Undo/Redo:**
  - Hover over any contour point to magnify it and read exact `(index, Upper/Lower/LE/TE, x/c, y/c)` coordinates; toggle **`2.5x Y-Zoom`** for fine boundary-layer fairing.
  - Select multiple points via **`Ctrl + Click`**, **`Shift + Click`** (range), **`Shift + Drag`** (marquee selection box), or **`Ctrl + A`**.
  - Drag selected points together in a single undo step (**hold `Shift` while dragging** to lock purely vertical thickness/camber edits or purely horizontal `x/c` shifts), nudge with **`Arrow` keys** (`0.05% c`, or **`Shift + Arrows`** for `10x`), enter exact numeric `x/c` and `y/c` values, apply **`Smooth`** (Laplacian fairing), **`Delete Pts`**, **`Thickness +/-5%`**, and **`Undo / Redo` (`Ctrl+Z` / `Ctrl+Y`, 64 steps)**.

---

### 4. Configuring `Regimes & Physics`, 3D Wake Rollup (`neL = 1`) & Running the Solver

![KSE Aero — Visual Regimes & Physics Tab with 1-Click 3D Rolled-Up Free-Vortex Wake (neL = 1), Ground-Effect Mirror Plane (ekR = 1) & Polar Sweep Generator](.github/screenshots/regimes_wake_tab.png)

1. Open **`Regimes & Physics`** in the bottom dock (or **`Tools -> Regimes, 3D Wake Rollup (neL=1) & Ground Effect...`**) to configure flight conditions and physical models visually without editing fixed-column text:
   - **1-Click `Solve 3D Rolled-Up Wake (neL = 1)`:** enables nonlinear 3D free-vortex wake relaxation (`neL = 1`), turns on the 3D `Vortex Wake` layer, and solves the rolled-up tip and flap vortex sheets.
   - **Physics & Reference Geometry:** toggle **`Ground-Effect Mirror Image Plane (ekR = 1)`**, **`Half-Span Symmetry (suM = 1)`**, **`Viscous Iterations (viS)`**, **`Outer Iterations (itR)`**, wake step `dp` / downstream limit `xend` / `ANGPEL`, and automatic (`chR = -1`) or manual `(Sk, Bk, Lk, Xc, Yc, Zc)` reference dimensions.
   - **Polar Sweep Generator & Editable Regime Table:** generate uniform `Alpha` sweeps (`Start..End..Step, Mach, Re, H_ekr`) in one click or edit/add/delete individual flight regime rows directly.
2. Select the aerodynamic closure in the top toolbar (or **`Tools -> Solver Closure Mode`**):
   - **`Viscous BLAYER (Native)`** — coupled potential + hybrid laminar/transition/turbulent boundary layer with viscous transpiration and compressible Squire-Young profile drag.
   - **`Viscous Smooth (Thwaites/Head)`** — smooth integral boundary-layer closure (Thwaites laminar + Michel transition + Head entrainment turbulent + Ludwieg-Tillmann skin friction).
   - **`Inviscid (Potential Flow)`** — fast Prandtl-Glauert compressible 3D panel-vortex solution with Trefftz-plane induced drag.
3. Click **`Run Solver`** (or press **`F5`**). Solving runs on a background thread with a live timer while the 3D viewport stays interactive; once finished, KSE Aero automatically selects the cruise regime closest to `alpha = +4°`.
4. Step across solved `(Mach, alpha, beta)` flight regimes using the **`Regime`** bar below the top toolbar or the **`Left` / `Right` Arrow** keys while watching surface `Cp` contours, isolines, wakes, and 3D section hedgehogs evolve in real time.

---

### 5. Analyzing 15 Scalar Fields, `BORDER` Colormaps, Isolines & 3D Cross-Sections

![KSE Aero — Twin-Boom Scout 3D UAV Multi-Element Aerodynamic Pressure, Section Hedgehog, and Wake Analysis](.github/screenshots/scout_twin_boom_3d.png)

- **Field & Palette Controls (Left Sidebar, `Palette` Menu & Floating `BORDER` Modal):**
  - Choose any of the **15 aerodynamic scalar fields** (pressure `Cp`, suction `-Cp`, incompressible `1 - |V|^2`, speed `|V|`, velocity components `U/V/W`, residual `Vn`, strip lift/normal/circulation/center-of-pressure, imported `.geo/.dat` values, or `Element Color`).
  - Switch between **7 built-in palettes** (`Classic Red-Blue`, `High Suction -6..+1`, `Classic 16-Band`, `Classic Thermal`, `Coolwarm`, `Turbo`, `Viridis`); diverging pressure palettes strictly anchor `0.0` to pure white `[255, 255, 255]` even on asymmetric `[Min .. Max]` intervals.
  - Enable **`Isolines`** (with `4..40` anti-aliased GPU shader contour levels), **`Stepped`** discrete bands, **`Invert`**, or **`B&W`** monotonic grayscale mode for monochrome publications, and customize/save exact `(Value, RGB)` threshold stops via **`BORDER`** (or **`Palette -> Edit Color Table (BORDER)...`**).
- **3D Cross-Section Slicer & Normal Pressure Hedgehog (`3D Section` Toolbar Toggle & Inline Slicer):**
  - Slice the entire 3D aircraft by any spanwise **`Z = const`**, axial **`X = const`**, or waterline **`Y = const`** plane using the live inline controls in the left sidebar or directly above the synchronized 2D **`3D Section Cut`** chart inside **`Results`**.
  - Inspect the 3D intersection contour together with **3D outward surface-normal `-Cp` pressure vectors and outer envelope curves** (revealing leading-edge suction peaks, upper/lower lifting loops, and dual main-wing + slotted-flap pressure distributions).

---

### 6. Multi-Object Overlays, Spatial Filtering, Mesh Quality & Raw `.in` Deck

Open **`Scene & .in Deck`** in the bottom dock (or via **`Tools`**) and switch cleanly between its three sub-views:

- **`Overlays & Spatial Filter`:** clip visualization and 4-column `.geo` / `.dat` scalar exports to **`All Surfaces`**, **`Upper Surface Only`**, or **`Lower Surface Only`** within `[Xmin..Xmax] x [Zmin..Zmax]`, and overlay multiple `.in`, `.ou`, `.geo`, `.dat`, `.3dr`, or `.3do` models with independent 6-DOF `Move / Rotate / Scale / Mirror` transforms.
- **`Mesh Quality`:** run a configurable tolerance scan (`epsilon`, default `1e-4 m`) to detect near-duplicate micro-gap vertices, collapsed edges, zero-area panels, and warped (`> 25°`) quadrilaterals, highlighting suspect nodes directly in 3D.
- **`Raw .in Deck`:** inspect or manually edit the synchronized fixed-column `I3` / `F7.0` input deck with live 3D preview.

---

### 7. Multi-Run Polar Comparisons, Split View, Maximize Dock & Engineering Exports

![KSE Aero — Multi-Run 2D Polar Comparison PNG Export (Clean Falcon vs Single-Slotted Flap +28 deg)](.github/screenshots/multirun_lift_polar.png)

- **Multi-Run Comparison & `Results` Tab (`Plots | Table | Split`):**
  - Click **`Pin Current Run`** (with an optional custom label such as `Clean`, `Slotted Flap +28 deg`, or `Custom Airfoil`) to snapshot the active solver run. Check or uncheck pinned runs to overlay dashed comparison curves across all **6 Global Polar Views** (`CY(alpha)`, `CYV(CX_total)`, `MZ(alpha)`, `K = L/D(alpha)`, `CX(alpha)` drag breakdown, `CZ / MX / MY(beta)`) and **Local Distribution Views** (spanwise `CY(Z)`, circulation `Gamma(Z)`, and chordwise `-Cp(x/c)`).
  - Switch smoothly between **`Plots`**, **`Table`** (18-column sortable/clickable aerodynamic polar table with TSV clipboard copy), and **`Split`** (side-by-side Polar chart + Table) without losing active regime selection, or click **`Maximize`** (`Restore`) on the right edge of the bottom dock header to expand the dock to `74%` of window height.
  - Click **`PNG...`** above either the Polar or Local chart to export a publication-grade **`1400x860` anti-aliased 2D chart `.png` figure** with full multi-run legends.
- **`Export` Menu:** export native 4-sheet **Excel Workbooks (`.xlsx`)** (`Polar`, `Strip_Loads`, `Structural_Loads`, `Panel_Cp`) with embedded Excel XY scatter charts, **`.csv`** polar tables, **binary `.STL`** 3D CAD surface meshes (Siemens NX / SolidWorks / ANSYS SpaceClaim), **ANSYS `External Data` surface-pressure `.CSV` (Pa)**, full **`.ou`** reports (including both `NBL` strip tables and viscous iteration history), **`res`** summaries, **`.geo` / `.dat`** 3D geometry & scalar meshes, **AutoCAD `3DFACE` (`.dxf`)**, **`.pel`** vortex wake ribbons, and **`.png` / Clipboard (`Ctrl+Shift+C`)** 3D renders.

---

## Technical Reference

### 15 Aerodynamic Scalar Fields

| # | Scalar Field | Symbol / Unit | Scope | Physical Definition & Diagnostic Purpose |
| :-: | :--- | :---: | :---: | :--- |
| 1 | **`Cp (Pressure Coefficient)`** | `Cp` | Panel | Compressible Prandtl-Glauert surface pressure coefficient $C_p$ |
| 2 | **`-Cp (Suction Peak Up)`** | `-Cp` | Panel | Negated pressure coefficient $-C_p$ (suction peaks appear as positive maxima) |
| 3 | **`Cp_incomp (1 - \|V\|^2)`** | `Cp0` | Panel | Incompressible Bernoulli pressure $1 - (U^2 + V^2 + W^2)$ for compressibility comparison |
| 4 | **`\|V\| (Velocity Magnitude)`** | `\|V\|` | Panel | Dimensionless surface flow speed $\sqrt{U^2 + V^2 + W^2} / V_\infty$ |
| 5 | **`U (Axial Velocity Vx)`** | `U` | Panel | Longitudinal surface velocity component along $+X$ |
| 6 | **`V (Vertical Velocity Vy)`** | `V` | Panel | Vertical upwash / downwash surface velocity component along $+Y$ |
| 7 | **`W (Spanwise Velocity Vz)`** | `W` | Panel | Lateral crossflow velocity component along $+Z$ (sweep & tip-vortex diagnostic) |
| 8 | **`Vn (Normal Residual V.n)`** | `Vn` | Panel | Flow-tangency boundary-condition residual $\mathbf{V} \cdot \mathbf{n}$ ($\approx 0$ on closed walls) |
| 9 | **`Cy_strip (Strip Lift)`** | `Cy` | Strip | Local spanwise strip lift coefficient $C_{y,\text{strip}}$ |
| 10 | **`Cn_strip (Strip Normal Force)`** | `Cn` | Strip | Local spanwise strip normal-force coefficient $C_{n,\text{strip}}$ |
| 11 | **`Gamma (Bound Circulation)`** | `Gamma` | Strip | Strip bound vortex circulation $\Gamma$ (`GVOR`) from Trefftz-plane integration |
| 12 | **`_Gamma (Normalized Circulation)`** | `Gamma_n` | Strip | Dimensionless normalized spanwise circulation $\Gamma / \overline{|\Gamma|}$ |
| 13 | **`-Mz/Cy (Strip Center of Pressure)`** | `x_cp` | Strip | Local strip pitching-moment-to-lift ratio $-M_z / C_y$ |
| 14 | **`GEO/DAT Scalar (File Values)`** | `Val` | Nodal | Direct 4-column nodal scalar values imported from `.geo` or `.dat` files |
| 15 | **`Element Color (Geometry)`** | `ID` | Element | Distinct color-coding by geometric element ID (fuselage, wing bays, coves, flaps, tails) |

---

### Supported File Formats

| Direction | Extension | Description |
| :---: | :--- | :--- |
| **Import & Export** | **`.in`** | Fixed-column (`I3` / `F7.0`) parametric 3D aircraft & regime deck (`IT = 0` airfoils, `IT = 1` fuselages, `IT = 2` wings/flaps/tails, `IT = 3` nacelles, `IT = 4` jets, `ICO` junctions, `plV` probes, `lnT` streamlines) |
| **Import & Export** | **`.ou`** | Full multi-regime aerodynamic output report (global body/wind polars, viscous & Trefftz drag, strip `IBLOCK` tables, 3D panel corner coordinates & surface flow vectors) |
| **Import & Export** | **`.geo`** | 3-column (`X Y Z`) 3D quadrilateral panel mesh or 4-column (`X Y Z Scalar`) nodal scalar mesh |
| **Import & Export** | **`.dat`** | 4-column (`X Y Z Scalar`) 3D nodal aerodynamic scalar distribution **and** 2-column UIUC Selig / Lednicer 2D airfoil contour coordinates |
| **Import & Export** | **`.cfg`** | `BORDER` colormap threshold & hexadecimal RGB palette file |
| **Import** | **`.3dr`** | Multi-block 3D quadrilateral surface mesh and polylines |
| **Import** | **`.3do`** | 3D geometric primitives (`<Polyline 3D>` and `<Polygon 3D>` blocks) |
| **Export** | **`.xlsx`** | 4-sheet native Excel workbook (`Polar`, 21-column `Strip_Loads`, `Structural_Loads`, `Panel_Cp`) with embedded Excel XY scatter charts |
| **Export** | **`.stl`** | Binary 3D CAD triangulated surface mesh (honoring symmetry mirror) for Siemens NX, SolidWorks, ANSYS SpaceClaim, and 3D slicers |
| **Export** | **`.csv` / TSV** | Polar CSV, ANSYS Mechanical `External Data` surface-pressure CSV (`X, Y, Z, Pressure_Pa`), or 1-click Excel TSV clipboard tables |
| **Export** | **`res`** | Compact multi-regime aerodynamic polar summary table |
| **Export** | **`.dxf`** | Standard AutoCAD `3DFACE` 3D surface mesh for CAD / CAE import |
| **Export** | **`.pel`** | Relaxed 3D nonlinear free-vortex wake sheet geometry |
| **Export** | **`.png`** | Direct OpenGL framebuffer 3D render and `1400x860` 2D chart figures (plus `Ctrl+Shift+C` OS Clipboard image copy) |

---

### Keyboard & Mouse Shortcuts

| Shortcut / Input | Action |
| :--- | :--- |
| **`Left Mouse Drag`** | Orbit 3D camera around target |
| **`Right / Middle Drag`** or **`Shift + Left Drag`** | Pan 3D camera in view plane |
| **`Mouse Wheel`** | Smooth exponential zoom |
| **`Left Click`** *(on 3D panel)* | Pick panel (`Panel Info` telemetry + active strip synchronization) |
| **`Double Left Click`** or **`F`** | Fit 3D aircraft model to viewport (aspect-aware) |
| **`Left Arrow` / `Right Arrow`** | Step backward / forward across solved flight regimes |
| **`F5`** | Run 3D aerodynamic solver on active `.in` deck |
| **`W` / `L` / `O`** | Toggle **Wireframe** / **3D Studio Lighting** / **Orthographic Projection** |
| **`Ctrl + O`** | Open model file (non-blocking system file dialog) |
| **`Ctrl + Shift + O`** | Open built-in cross-platform File Browser modal |
| **`Ctrl + S` / `Ctrl + Shift + S`** | Save `.in` deck (prompts new filename first when a disk `.in` file was modified) / Save `.in` deck As... |
| **`Ctrl + Z` / `Ctrl + Y`** | Undo / Redo (64 steps) inside `2D Airfoils` Studio |
| **`Ctrl+Click` / `Shift+Drag`** | Multi-point toggle & marquee box selection inside `2D Airfoils` Studio |
| **`Shift + Drag` / `Shift + Arrows`** | Single-axis (`X` or `Y`) drag lock / `10x` fine vertex nudge inside `2D Airfoils` Studio |
| **`Ctrl + R`** | Reload current file from disk |
| **`Ctrl + W`** | Close current model and clear workspace |
| **`Ctrl + D`** | Show / hide bottom engineering dock |
| **`Ctrl + Shift + C`** | Copy 3D OpenGL viewport render to clipboard |
| **`F1`** | Open / close Keyboard & Mouse Shortcuts window |
| **`Escape`** | Close active modal browser window |
| **`Ctrl + Q`** | Exit **KSE Aero** |

---

## Download, Build & CLI Automation

### Pre-built Binaries (GitHub Releases)

Download the latest standalone archive from the [GitHub Releases](https://github.com/kse26-ua/kse-aero/releases) page:

- **Windows (`x86_64`, `kse-aero-v*-windows-x86_64.zip`):** extract the ZIP archive to any folder and double-click `kse-aero.exe` (no extra DLLs or runtime required; if Windows SmartScreen prompts on an unsigned open-source binary, choose **More info -> Run anyway**).
- **macOS (`Universal Apple Silicon & Intel`, `kse-aero-v*-macos-universal.zip`):** extract the ZIP archive and drag `KSE Aero.app` to `Applications`. Because the bundle is ad-hoc signed, on first launch run `xattr -cr "/Applications/KSE Aero.app"` (or Right-click -> **Open**).
- **Linux (`x86_64`, `kse-aero-v*-linux-x86_64.tar.gz`):** extract the tarball, run `./kse-aero --install-desktop` once to register the launcher and icon, then launch `./kse-aero`.

### Build Release Binary

Requires Rust stable (`1.95+`, Edition `2024`) and standard system OpenGL 3.3 / windowing libraries on Linux (`libGL`, `libxkbcommon`, X11 or Wayland; zero extra packages needed on Windows or macOS):

```bash
git clone https://github.com/kse26-ua/kse-aero.git
cd kse-aero
cargo build --release
```

### Desktop Launcher & Icon Registration (Linux X11 / Wayland)

Run once after building or relocating the binary to register the application launcher and icons (normal startup never modifies desktop files):

```bash
./target/release/kse-aero --install-desktop
```

### Interactive & Headless CLI Usage

```bash
# Launch interactive 3D Aerodynamic Studio (opens clean workspace with Quick-Start Welcome Card)
./target/release/kse-aero

# Open any .in, .ou, .geo, .dat, .3dr, or .3do file directly
./target/release/kse-aero path/to/aircraft.in

# Headless batch solve + standalone Excel (.xlsx) workbook generation for CI & parametric sweeps
./target/release/kse-aero --headless-check path/to/aircraft.in --xlsx aircraft_polars.xlsx
```

### Verification Suite

```bash
cargo clippy --all-targets -- -D warnings
cargo test --release -- --nocapture
```

---

## License

Licensed under the **MIT License** — see [`LICENSE`](LICENSE) for full details.

## Author

**Andrii Tatarenkov** — Kyiv School of Economics (`andrii.tatarenkov.26@kse.org.ua`)
