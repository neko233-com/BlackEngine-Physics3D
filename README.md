# BlackEngine-Physics3D

Teaching-grade **3D rigid body physics** for [BlackEngine](https://github.com/neko233-com), written in
[Wang](https://github.com/neko233-com/wang). Spheres, oriented boxes and infinite planes, real
quaternion rotation, sequential-impulse solver with Coulomb friction, sleeping, raycast, cone
impulses for explosions and a few gameplay helpers (arc prediction, aim solving).

The point is *game feel*, not research accuracy: an Angry-Birds-grade slingshot, crates that tip
over, balls that bounce and settle, props that go to sleep so a scene of 500 bodies costs ~1 ms.

- Package: `blackengine-physics3d` `0.1.0`
- Entry: `src/Lib.wang`, namespace `physics3d`
- Test suite: `tests/Physics3D.test.wang` — **16/16 green**
- Benchmark: `bench/Bench.wang` (native AOT, numbers below)

## Quick start

```wang
import "../src/Lib.wang" as p;

fn main() {
    let w: p.World = p.NewWorld();               // gravity -9.81, 60 Hz, 8 iterations
    w.AddPlane(0.0, 0.0, 0.0, 0.0, 1.0, 0.0);    // ground y = 0
    let crate: int32 = w.AddBox(0.0, 0.6, 0.0, 0.5, 0.25, 0.5, 1.0);
    let ball: int32 = w.AddSphere(-2.0, 1.5, 0.0, 0.4, 1.0);
    w.SetRestitution(ball, 0.85);
    w.SetVelocity(ball, 7.0, 2.5, 0.0);

    var i: int32 = 0;
    while (i < 600) {
        w.Step(1.0 / 60.0);                      // accumulator, max 6 substeps
        i += 1;
    }
    Io.Println("crate y=" + ToString(w.PosY(crate)) + " asleep=" + ToString(w.IsSleeping(crate)));
}
```

## What is in the box

| Area | API |
| --- | --- |
| World | `NewWorld`, `NewWorldGravity(gy)`, `SetGravity`, `Step(dt)`, `StepFixed()`, `Iterations`, `FixedDt`, `MaxSubSteps` |
| Bodies | `AddSphere(x,y,z,r,mass)`, `AddBox(x,y,z,hx,hy,hz,mass)`, `AddPlane(x,y,z,nx,ny,nz)`, `RemoveAt` |
| Read state | `PosX/PosY/PosZ`, `VelX/VelY/VelZ`, `QuatX/QuatY/QuatZ/QuatW`, `AngVelX/Y/Z`, `RadiusOf`, `MassOf`, `TagOf`, `IsSleeping`, `IsStatic`, `SpeedOf`, `KineticEnergy`, `AwakeCount`, `BodyCount` |
| Write state | `SetPosition`, `SetVelocity`, `SetAngularVelocity`, `SetEuler(x,y,z)`, `SetRestitution`, `SetFriction`, `SetTag`, `ApplyImpulseTo` |
| Queries | `Raycast(ox,oy,oz,dx,dy,dz,maxDist) -> Hit`, `PointBodies(x,y,z)`, `ContactCount`, `ContactAt(i)` |
| Engine connector (`src/Adapter.wang`) | `PackTransforms(world)`, `PackVelocities(world)`, `PackImpacts(world, minImpact)`, `STRIDE_TRANSFORM`, `STRIDE_VELOCITY`, `STRIDE_CONTACT` |
| Gameplay | `Explode(x,y,z,radius,strength)`, `PredictArc(...)`, `AimSpeedToHit(...)` |
| Tuning | `SLOP`, `CORRECTION`, `MAX_SPEED`, `MAX_ANGVEL`, `SLEEP_*`, `REST_THRESHOLD` |

Mass properties are derived from shape: sphere `I = 0.4·m·r²`; box uses the isotropic average of
the three principal inertias, `m·((a²+b²)+(b²+c²)+(a²+c²))/36`, which keeps inverse inertia a single
scalar and behaves correctly for gameplay-scale boxes.

## Solver design

Step order (textbook): `integrate velocity → broadphase → solve velocity → integrate position →
correct position → update sleep`.

1. **Broadphase** — AABBs rebuilt once per step after position correction; sweep-and-prune on X.
2. **Narrowphase** — sphere/sphere, sphere/box (local clamp), sphere/plane, box/plane (up to four
   corners below the plane), box/box (15-axis SAT, 3+3+9 cross axes).
3. **Manifold** — box/box takes the *deepest face* of B along the contact normal, as a band of up to
   four vertices. Picking "vertices of B inside A" instead loses half the points as soon as the boxes
   sit a fraction of a millimetre askew, and a two-point diagonal manifold lets the upper box rock
   while it keeps sinking — that was the root cause of the stack that sheared itself apart.
4. **Velocity solve** — `Iterations` passes of accumulated (clamped) normal impulses; the total can
   never pull a pair together. Restitution is frozen **before** the loop as a target velocity
   (`Bias = -e·vn0`) and the loop drives `vn → Bias`. Re-deriving `(1+e)·vn` inside the loop has the
   fixed point `vn = 0`, i.e. it silently turns every bouncing body inelastic. Penetration deeper
   than `SLOP` adds a Baumgarte term (`BAUMGARTE·(depth−SLOP)/dt`, capped at `MAX_BIAS`); without it
   a heavy stack keeps sagging between positional corrections.
5. **Friction** — two deterministic tangents derived from the normal (not from the live velocity),
   each with its own accumulated impulse inside the same loop, clamped together to a circle of radius
   `μ·JN`. One tangent leaves the direction orthogonal to it completely unbraked, and a
   non-accumulated pass has to be run outside the loop (where it gets magnified by the iteration
   count) — both failures look like "the stack shears sideways".
6. **Position** — split correction after the move: `max(depth − SLOP, 0)·CORRECTION / invMass`.
7. **Sleep** — displacement based (`moved < SLEEP_MOVE` or slow, plus small spin, for
   `SLEEP_TIME`). Velocity thresholds alone never trigger: solver jitter keeps instantaneous speed
   above any sane limit. A sleeping body is woken only by a neighbour faster than `WAKE_SPEED`.

Quaternions are integrated as `q += 0.5·ω×q·dt` then renormalised; world→local uses the transpose of
the rotation matrix (unit quaternion), so box corners are exact under arbitrary orientation.

## Benchmark (native AOT, 60 Hz, 8 iterations, 300 steps)

| Scene | Bodies | Contacts | ms/step |
| --- | --- | --- | --- |
| 3 columns × 3 boxes | 10 | 7 | 0.09 |
| 6 columns × 3 boxes | 19 | 17 | 0.13 |
| 216 spheres settled on the ground | 217 | 196 | 0.41 |
| 512 spheres settled | 513 | 196 | 1.24 |
| 96 boxes + 96 spheres | 193 | 494 | 1.94 |

Iterations are the price of height: a 6-box tower is stable at `Iterations = 30` (0.5 ms/step for the
tower alone), while the default 8 is enough for piles three high. Budget ~5 iterations per box of
stack, and keep the default for everything that is not a Jenga tower.

Reproduce: `wang build-bin -o /tmp/bp bench/Bench.wang && /tmp/bp/blackengine-physics3d`.

## Known limits (0.1.0)

- Stacks: stable **6 boxes high** at `Iterations = 30`; 8-high still topples, because Gauss–Seidel
  converges linearly in the stack height and a fixed iteration budget stops being enough. There is a
  contact impulse cache (`Warm`, `WarmCache`, keyed by pair + contact point quantised in A's local
  frame, with a 3 mm point check) but it is **off by default and off in spirit**: measured over
  5–8 box towers it was neutral-to-worse at 8 iterations and worse at 30, since a cached impulse
  that lands on the wrong corner of a manifold is pure torque. Treat it as scaffolding for a proper
  block solver, not as a feature.
- Shapes: sphere, box, infinite plane. No capsule, mesh, or triangle soup.
- Static-vs-static pairs are skipped; there is no CCD, so keep speeds under `MAX_SPEED` (120 m/s).
- Sleeping bodies are woken by contact, not by raycasts.

`bench/Stacking.wang` prints the table these limits come from (AOT, Windows amd64;
macOS arm64 agrees within a few mm). 900 steps, one box resting on the next:

| boxes | 8 iters | 16 | 32 | 64 | 128 |
| --- | --- | --- | --- | --- | --- |
| 2 | ok | ok | ok | ok | ok |
| 4 | ok | ok | ok | ok | ok |
| 6 | fell | fell | ok | ok | ok |
| 12 | fell | fell | fell | fell | fell |

`Warm = true` on the same table: 2 and 4 boxes hold at 8 iterations, 4 boxes already
fall at 32, and everything above four falls at every iteration count — the cached
impulse lands on the wrong corner of the manifold often enough to be net torque.
Two fixes are queued and neither is in yet: persistent manifolds (carry the point
ids across frames instead of re-deriving them) and shock propagation (solve the
stack bottom-up with the lower body frozen at infinite mass). Until then, build
towers out of fewer, larger boxes or pre-fracture them as one rigid body.

## Wang notes

- No implicit `int32 → float64`; write `steps as float64`.
- `Time.NowUs()` is not available on the macOS AOT backend, use `Time.NowMs()`.
- Mutating a body through a borrowed `Contact` triggers `E_BORROW_WRITE`; impulses go through
  `Body.ContactImpulse(...)` called on `Bodies.Get(id)`.
- Strings have no `\"` escape.

## Test + build

```bash
wang test                 # 16 tests
wang check src/Lib.wang
wang build-bin -o /tmp/bp bench/Bench.wang
```

## Networking / determinism

`src/Net.wang` ships the pieces a lockstep or rollback netcode needs, and nothing
that guesses at your transport:

- `Snapshot(w)` / `Restore(w, snap)` -- a flat `float64` list, 15 values per body
  (`STRIDE_BODY`) behind a 3-value header (version, step, body count). `Restore`
  rejects a body-count mismatch outright instead of half-applying.
- `StateHash(w)` -- FNV-1a over the state quantised to a 1e-4 grid. A last-bit
  difference is not a desync anyone can see, so the hash ignores it; a real
  divergence shows up as a different hash on the exact step it happened.
- `CmdQueue` / `Cmd` -- per-step player input (`PushImpulse`, `PushHit`).
  `ApplyAt(w, step)` consumes everything up to `step`, skipping commands from an
  already-simulated step so a late packet cannot replay them.
- `Resim(w, snap, cmds, from, to)` -- rollback and replay from a snapshot.

The contract the solver already keeps, which is what makes this work: fixed
`dt`, body ids assigned in creation order and never recycled, no wall clock and
no RNG anywhere in the step, and contacts solved in a stable order.

Bounds to be honest about: reproducible on the same binary and platform, not
proven identical across arm64 / x86_64 / wasm (the solver uses `Math.Sin/Cos` in
quaternion integration, and libm last bits are not guaranteed). The hash exists
precisely so you can detect a cross-platform split instead of silently playing
two different games.

MIT licensed.

## Spatial index, AOI and broadphase choice (0.4.0)

`src/Spatial.wang` + `src/AOI.wang` cover the crowd case: a uniform 3D grid with
13-half-space pairing, an octree for ranged queries, and an AOI service with
incremental enter/leave diffing.

- `Grid3D` — rebuilt per step, CSR layout. Each body registers in the single cell
  of its **centroid**; `Build` grows the cell to at least the largest non-giant
  extent and clamps the total to `GRID_MAX_CELLS` (1,048,576) with int64 math —
  a 200k-wide plane otherwise overflows int32 into a negative cell count and the
  build indexes straight off the end (that was a real crash, now guarded).
  `Pairs()` walks the 13 half-space neighbours (dz 0..1, dy -1..1, dx per rule),
  so no pair is produced twice and no dedupe is needed. Bodies larger than
  `8 x cell` (floors, walls) go to `Big` and are paired explicitly.
- `Octree3D` — 8 children, `QueryBox` / `QuerySphere` / `Nearest(x, y, z, k)`.
  Redistribution runs only on the **first** overflow of an unsplit node; redoing
  it on every later insert is O(n^2) (measured 271 ms for 8k inserts, now 3 ms).
- `AOI3D` — same shape as 2D: `UpdateViewer` is O(visible) via stamp arrays,
  `LodOf(v, id, near, far)` drives near/far/cull rendering, `QueryRadius` returns
  sorted ids.

Broadphase is opt-in in `src/Lib.wang`:

```wang
w.SetBroadphase(p.BROAD_GRID);   // default is BROAD_SAP
w.SetBroadphaseCell(1.5);        // 0 or negative = auto from scene extents
```

Measured, AOT, Apple silicon, `bench/Spatial.wang`:

| scene | result |
| --- | --- |
| 8k bodies, r 0.5, 1 m lattice (20^3) | 9261 cells, build 2 ms, pairs 7 ms, 93556 pair tests |
| 64k bodies, same lattice (40^3) | 68921 cells, build 9 ms, pairs 58 ms, 789516 pair tests |
| octree 8k inserts + 1000 box queries | insert 3 ms, queries 59 ms (271350 hits) |
| AOI 8k entities x 200 viewers, r 6 m | index 1 ms, first tick 19 ms, steady 22 ms, avg visible 1249 |
| AOI 64k entities x 200 viewers, r 6 m | index 7 ms, first tick 30 ms, steady 33 ms, avg visible 1617 |
| AOI 64k entities x 200 viewers, r 20 m | first tick 313 ms, steady 387 ms, avg visible 28922 |

The last row is the honest worst case: a radius covering the whole level means
everyone sees everyone, so cost is `viewers x visible` (~5.8M visibility
entries/tick). Keep AOI radii tight, or run AOI on a coarser tick than the
physics step. Grid pairing at 64k bodies is 58 ms/step — beyond a 60 Hz budget,
so for that density use fewer solver iterations or split the level into cells
that only interact at the boundary.

## Engine integration (`src/Adapter.wang`)

The engine never reaches into `World` internals: `Adapter` hands it flat
`List<float64>` buffers plus scalar counters. Beside the transform / velocity /
impact packers it exposes the spatial layer, so a renderer and a gameplay system
can both be driven from the same world:

| entry | shape | use |
| --- | --- | --- |
| `ApplyBroadphase(w, kind, cell)` | - | pick SAP (`0`) or grid (`1`) from gameplay config; `cell <= 0` derives the cell from scene extents |
| `PackAOI(ao, viewer, near, far)` | `id, lod` pairs (`STRIDE_AOI_VIEW = 2`) | one viewer's visible set with its LOD band, ready for the renderer |
| `PackRange(...)` | ids (`STRIDE_RANGE = 1`), id-sorted | gameplay range answers: taunt radius, chain lightning, "first N in range" |
| `AoiViewCount(buf)` / `RangeCount(buf)` | int | element counts for the two buffers above |

`PackRange` is id-sorted on purpose: a networked skill that picks "the first N in
range" then picks the same N on every peer.

One broadphase detail worth knowing when you pick a small explicit cell: a giant
(ground, wall) is not registered in any cell, and small bodies are bucketed by
their centroid. A giant's scan is therefore widened by the largest small-body
extent (`Pad` cells) - without that widening a box hovering half a cell above the
floor pairs with nothing and drops straight through. Both suites keep it as a
regression case (`ExplicitCellBoxDoesNotFallThrough*`), and the fixed result is
bit-identical to SAP in that scene.
