# Preliminary Design Tool for Semi-Hollow Airfoils

A MATLAB-based structural analysis tool for early-stage wing design. It estimates shear, bending moment, slope, and deflection along a semi-wing's span using Euler–Bernoulli beam theory, without requiring full 3D meshing and FEA at the conceptual design stage.

## Why this exists

Finite Element Analysis (FEA) is the standard for validating wing structures, but meshing the internal geometry (skin, stringers, ribs) is slow and discourages fast iteration between design proposals. This tool trades some FEA fidelity for speed: given airfoil profile, material, stringer layout, and rib spacing, it returns deflection and load distributions in seconds instead of minutes/hours, making it suitable for quick parametric sweeps before committing to a full FEA validation pass.

Validated against MDSolid (simple cases) and SolidWorks FEA (variable cross-section / non-uniform load cases), with relative errors generally under 1%, except for a more geometrically complex NACA0012 case (~8%, see [Validation Results](#validation-results)).

## How it works

The wing is idealized as a **cantilever beam**: fixed at the root (x = 0), free at the tip (x = b). The governing equation is the Euler–Bernoulli beam equation:

```
d²/dx² [ EI(x) · d²w(x)/dx² ] = q(x)
```

where `EI(x)` is the (possibly varying) bending stiffness and `q(x)` is the distributed load along the span. The tool solves this via **successive numerical integration** (quadruple integration scheme), rather than a stiffness-matrix/FEA approach — this is what makes it fast, but it currently neglects torsion (load is assumed to act through the centroid) and assumes linear-elastic, small-deformation behavior.

### Pipeline

```
MAIN.m
  ├─ defines geometry (span, root/tip chord, material E)
  ├─ builds q(x)        — distributed aerodynamic load
  ├─ builds I(x)         = I_skin(x) + I_stringers(x) + I_ribs(x)
  │     ├─ section_inertia()              → skin contribution (closed airfoil polygon)
  │     └─ section_inertia_composite()    → stringers, via parallel-axis theorem
  ├─ EI(x) = E .* I(x)
  ├─ Beamsolve(x, q, EI)  → V(x), M(x), theta(x), v(x)
  └─ Beamplot(results)    → 4-panel plot of results
```

## Repository structure

```
.
├── MAIN.m                          # Entry point: defines parameters, runs the pipeline
├── section_inertia.m               # 2nd moment of area of a closed airfoil polygon
├── section_inertia_composite.m     # Composite sections (stringers, cutouts) via Steiner's theorem
├── Beamsolve.m                     # Euler–Bernoulli solver (cantilever BCs)
├── Beamplot.m                      # 4-panel result visualization
└── naca2412.dat                    # Example airfoil coordinate file (x, y pairs)
```

## Function reference

### `MAIN.m`
Entry point. Defines span `b`, root/tip chord, material modulus `E`, total lift `L_total` (used to build an elliptical-ish `q(x)`), stringer geometry/position, and rib station locations. Calls the pipeline below and plots results.

### `section_inertia(coords)`
Computes the second moment of area of a **closed polygonal cross-section** (e.g., an airfoil outline) using the shoelace/Green's-theorem formula over the contour — no meshing required.

| | |
|---|---|
| **Input** | `coords` — `N×2` matrix of `(x, y)` points on the closed contour. Do not repeat the first point at the end; the function closes the polygon automatically. |
| **Output** | `Ix, Iy, Ixy` (about the centroid), plus `xc, yc, A` (centroid and area). |

### `section_inertia_composite(elementos)`
Extends the above to **composite sections** built from primitive shapes (rectangles, circles) at arbitrary positions, applying the parallel-axis (Steiner) theorem. Supports subtracting area (e.g., to model cavities/cutouts) via a sign flag.

| | |
|---|---|
| **Input** | `elementos` — array of structs, each with `.tipo` (`'rect'` or `'circ'`), shape dimensions (`.b/.h` or `.r`), centroid position (`.xc, .yc`), and `.signo` (`+1` add / `-1` subtract). |
| **Output** | `I_total` — combined second moment of area about the global neutral axis. |

### `Beamsolve(x, q, EI)`
Solves the Euler–Bernoulli equation for a **cantilever beam** via successive numerical integration.

| | |
|---|---|
| **Inputs** | `x` — span positions [m]. `q` — distributed load at each position [N/m]. `EI` — bending stiffness at each position [N·m²]. |
| **Boundary conditions** | Root (x=0): deflection = 0, slope = 0 (fixed). Tip (x=b): shear = 0, moment = 0 (free). |
| **Output** | `res` struct with fields `x, V, M, theta, v, EI, q`. |

### `Beamplot(res)`
Plots load distribution, shear diagram, bending moment diagram, and deflection in a 2×2 figure.

## Usage example

```matlab
% Minimal example — see MAIN.m for the full pipeline
x  = linspace(0, 1.2, 500);           % span [m]
q  = 50 * ones(size(x));              % constant distributed load [N/m]
EI = 70e9 * 5e-7 * ones(size(x));     % constant EI [N·m^2]

results = Beamsolve(x, q, EI);
Beamplot(results);
```

To model a real wing cross-section instead of a constant `EI`, build `I(x)` as the sum of skin, stringer, and rib contributions (see `MAIN.m`), then pass `EI = E .* I(x)` to `Beamsolve`.

## Validation results

Validated against SolidWorks FEA for five cross-section/load combinations (analytical MATLAB solution taken as reference; FEA is numerical):

| Case | Cross-section | Load | δ MATLAB | δ FEA | Relative error |
|---|---|---|---|---|---|
| 1 | Rectangular, constant | Constant (10000 N/m) | 0.1099 mm | 0.110 mm | -0.917% |
| 2 | Rectangular, constant | Non-linear (q = 25x²-1000x) | 0.06840 mm | 0.06851 mm | -0.1535% |
| 3 | Rectangular, tapered | Constant | 0.1863 mm | 0.1868 mm | -0.2748% |
| 4 | Rectangular, tapered | Non-linear | 0.1095 mm | 0.1098 mm | -0.2985% |
| 5 | NACA 0012 (extruded) | Constant (20 N/m) | 0.0248 mm | 0.0268 mm | -8.14% |

**Takeaways:**
- Errors stay under ~1% for prismatic/tapered rectangular sections, regardless of load type.
- Error grows substantially (~8%) for the airfoil cross-section case — likely due to the simplified torsion-free, centroid-loading assumption interacting with the airfoil's asymmetric geometry. Treat results for non-symmetric/airfoil sections with more caution than rectangular ones.

## Known limitations

- **No torsion**: load is assumed to pass through the section centroid (bending only). Real airfoil loading has an offset between the center of pressure and the structural axis, which this model ignores.
- **Linear-elastic, small-deformation** assumptions (standard Euler–Bernoulli limits).
- **Rib stiffness contribution** is modeled as a localized Gaussian bump rather than discrete structural elements — a modeling simplification, not a physical rib model.
- Physical prototype testing (to validate against real measured deflections, not just FEA) is planned but not yet incorporated into this repository's results.

## Roadmap

- [ ] Incorporate physical prototype test data (deflection under controlled loading) once available
- [ ] Investigate the larger error source in the airfoil (Case 5) validation
- [ ] Optional: extend to include torsion / center-of-pressure offset

## Background

Developed as part of a Mechatronics Engineering thesis project ("Modelado y construcción de prototipo de semi-ala hueca para avión") at Instituto Tecnológico de la Laguna (TecNM), under the supervision of Dr. Víctor Martínez Calzada.

## License

Add a license here if you intend others to reuse/modify this code (e.g. MIT). Currently unspecified.
