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