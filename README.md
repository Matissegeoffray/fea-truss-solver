# 2D Truss Solver — Finite Element Analysis from scratch

A direct-stiffness finite element solver for **2D pin-jointed trusses**, written from scratch in
Python / NumPy — no FEA library, every matrix assembled by hand.

Given the geometry, the material and the boundary conditions of a truss, the program computes the
**nodal displacements**, the **support reactions**, and plots the **deformed shape**.

> Mini-project — *Finite Element Analysis*, ESILV (Léonard de Vinci Engineering School, Paris).
> Major: Modelling & Computational Mechanics.

![Truss before and after deformation](assets/truss_before_after.png)

---

## What the program does

| Step | Description |
|---|---|
| 1. Input | `Coord` (node coordinates), `Connec` (rod connectivity), `Module` (Young's modulus), `Section` (cross-section area) |
| 2. Geometry | Length `L` and orientation `θ` of every rod, derived from the node coordinates |
| 3. Elementary stiffness | 4×4 matrix `Kᵉ` of each rod, expressed in the global frame |
| 4. Assembly | Scatter of every `Kᵉ` into the global matrix `K` (2Nn × 2Nn) |
| 5. Boundary conditions | Imposed displacements (`BC_Ux`, `BC_Uy`) and nodal loads (`BC_Fx`, `BC_Fy`) |
| 6. Reduction | Elimination of the constrained DOF rows/columns → `K_red`, `F_red` |
| 7. Resolution | Solve `[K_red]{q_red} = {F_red}` |
| 8. Post-processing | Rebuild the full `q`, compute reactions `R = K·q`, check global equilibrium, plot the deformed shape |

### Elementary stiffness matrix

For a rod of modulus `E`, section `S`, length `L` and orientation `θ`, with `c = cos θ` and `s = sin θ`:

```
            E·S   ⎡  c²    cs   -c²   -cs ⎤
    [Kᵉ] = ─────  ⎢  cs    s²   -cs   -s² ⎥
             L    ⎢ -c²   -cs    c²    cs ⎥
                  ⎣ -cs   -s²    cs    s² ⎦
```

Each rod contributes to the 4 DOF of its two end nodes; the assembly loop scatters those 4×4 blocks
into the global matrix at the positions given by `Connec`.

---

## Results — 3-rod truss, P = 10 kN

Steel rods (`E = 220 GPa`), node 1 free, nodes 2–4 pinned, load `P = 10 kN` applied at node 1 at 270°.

**Displacements of the loaded node**

| DOF | Value |
|---|---|
| `Ux₁` | −6.59 mm |
| `Uy₁` | −28.77 mm |

**Support reactions (N)**

| Node | Rx | Ry |
|---|---|---|
| 2 | +7 249.75 | 0 |
| 3 | −8 624.88 | +8 624.88 |
| 4 | +1 375.12 | +1 375.12 |

**Equilibrium check (validation)**

```
Σ Fx = -1.4e-12  ≈ 0   ✔
Σ Fy =  0.0            ✔
```

The reactions balance the applied load to machine precision — the assembly and the reduction are
consistent.

---

## Version 2 — inclined supports (local frames)

A real truss is not always supported along `x` and `y`: a roller on a 45° slope constrains the
displacement **normal to that slope**, not a global axis.

`truss_fem_solver_v2_local_frames.ipynb` handles this with a rotation matrix `T`, block-diagonal and
orthogonal, that rotates the DOF of the selected nodes into their own local frame:

```python
Reperes = {3: np.radians(45)}     # node 3 is supported on a 45° plane

Kt = T.T @ K @ T                  # stiffness expressed in the local frames
Ft = T.T @ F                      # loads entered in global → local frames
...
q  = T @ q_t                      # solution brought back to the global frame
```

The boundary conditions are then applied in the local frame, where the constraint becomes a single
DOF again, and the result is rotated back to the global frame for post-processing. The notebook
asserts that `T` is orthogonal and that `Kt` stays symmetric.

---

## Repository structure

```
.
├── truss_fem_solver.ipynb                  # main solver + before/after visualisation
├── truss_fem_solver_v2_local_frames.ipynb  # extension: inclined supports via rotation matrix
├── assets/
│   └── truss_before_after.png
└── README.md
```

## Running it

```bash
pip install numpy matplotlib
jupyter notebook truss_fem_solver.ipynb
```

Then edit the **Data** cell to describe your own truss:

```python
Coord  = np.array([[1,0], [0,0], [0,1], [2,1]])   # node coordinates
Connec = np.array([[2,1], [3,1], [4,1]])          # rods, by node number (1-indexed)
Module = np.array([220e9, 220e9, 220e9])          # Young's modulus per rod
Section= np.array([5e-6, 5e-6, 5e-7])             # cross-section area per rod
```

and run all cells.

---

## What this project taught me

- Building a global stiffness matrix **by assembly**, not as a black box — the DOF bookkeeping
  (`2·node−2`, `2·node−1`) is where the real work is.
- Handling boundary conditions by **reduction** rather than by penalty, and rebuilding the full
  solution vector afterwards.
- Using **global equilibrium (ΣF = 0)** as a self-check: the cheapest and most reliable validation
  of an FEA implementation.
- Change of frame as a **congruent transformation** `Tᵀ K T`, which preserves symmetry — the same
  idea that reappears everywhere in computational mechanics.

## Possible extensions

- Internal forces and stress per rod (tension / compression), with colour-coded plots
- Extension to 3D trusses (3 DOF per node)
- Beam elements (bending, 3 DOF per node in 2D)
- Reading the structure from a CSV / JSON input file instead of hard-coded arrays

---

*The course assignment PDF is not redistributed in this repository.*
