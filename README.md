# GravityBall Physics

<p align="center">
  <img src="https://github.com/user-attachments/assets/6f796b78-c998-458c-bd7e-05c1f626edeb"
       alt="GravityBall Physics Logo"
       width="400">
</p>

A modern, **header-only C++ 3D physics engine** designed for real-time game simulation.

GravityBall Physics provides rigid-body dynamics, collision detection, constraint solving, spatial partitioning, and physics queries in a self-contained C++ library.

- 🚀 Header-only architecture
- ⚡ Sequential impulse contact solving
- 📦 Stable box stacking and resting contacts
- 🎯 Deterministic simulation
- 🌍 Uniform-grid broad-phase collision detection
- 🎮 Unreal Engine integration (rendering only)

## Requirements

- **C++17 or later**
- A compatible C++ compiler with C++17 support

---

## Features

### Physics Simulation

GravityBall Physics uses a substepped simulation pipeline to update rigid bodies, resolve collisions, and enforce constraints.

The simulation supports:

- Dynamic, static, and kinematic rigid bodies
- Linear and angular velocity
- Gravity and force integration
- Configurable solver iterations
- Time scaling and maximum timestep clamping
- Sleeping and wake propagation
- Compound rigid bodies with multiple colliders
- Mass recentering and inertia calculations

The simulation divides each frame into smaller solver steps. This allows collision and constraint resolution to run multiple times per frame, improving stability when handling stacked objects and complex contact scenarios.

### Contact Solvers

Collision response is handled through specialized contact solvers.

**Dynamic Contact Solver**

Resolves collisions between movable rigid bodies. Contact impulses account for relative velocity, effective mass, restitution, friction, and angular response.

**Static Contact Solver**

Handles collisions against static geometry and resting bodies. It resolves normal impulses, penetration bias, and friction while maintaining stable resting contacts.

**Sphere Contact Solver**

Uses specialized sphere collision response, including rolling behaviour and adjustments to angular velocity to approximate rolling without slipping.

**Penetration Correction**

Separately corrects positional overlap between colliding bodies. Penetration slop prevents unnecessary corrections for small overlaps, while correction limits help avoid excessive positional changes.

### Joint Constraint Solvers

GravityBall Physics includes constraint solvers for connecting rigid bodies.

**Spring Joints**

Use Hooke's law to calculate spring forces based on displacement from the rest length. Damping is applied using relative velocity along the spring direction.

**Ball Joints**

Constrain two rigid bodies through local anchor points. The solver calculates corrective impulses along three axes to keep the anchors together while allowing rotational freedom.

### Collision Detection

The collision system supports multiple collider types and generates contact manifolds for collision resolution.

**Supported collider types:**

- Sphere
- Capsule
- Oriented bounding box (OBB)

**Static geometry:**

- Triangles
- Triangle-based terrain

Collision detection includes:

- Sphere-to-sphere
- Sphere-to-box
- Capsule-to-sphere
- Capsule-to-box
- Capsule-to-capsule
- Box-to-box using the Separating Axis Theorem (SAT)
- Sphere-to-triangle
- Capsule-to-triangle
- Box-to-triangle using SAT

### Contact Manifolds

Contact manifolds represent the contact information generated between colliders.

They store information such as contact positions, normals, penetration distances, and references to the participating bodies and colliders.

Manifolds are used by the contact solvers to calculate collision response and are maintained across simulation frames to track ongoing contact pairs.

The engine also combines contact information from multiple colliders belonging to the same rigid body, allowing compound objects to participate in collision resolution.

### Broad-Phase Collision Detection

GravityBall Physics uses a uniform spatial grid to reduce the number of collision checks required during simulation.

Rather than checking every collider against every other collider, the broad phase samples nearby grid cells to extract potential collision candidates.

Features include:

- Uniform spatial grid
- Dynamic body insertion and movement
- Static geometry partitioning
- Dedicated terrain grid support
- Nearby collider extraction
- Occupied-cell queries
- Brute-force broad-phase fallback

The broad phase reduces unnecessary collision checks before narrow-phase collision detection generates actual contact information.

### Terrain and Static Geometry

Static geometry can be represented using triangles and grouped into terrain structures.

Terrain creation accepts collections of triangles and organizes them into a spatial grid for efficient sampling during collision detection.

Supported operations include:

- Triangle-based terrain creation
- Automatic terrain bounds calculation
- Spatial subdivision of terrain geometry
- Static geometry sampling
- Collision detection against sphere, box, and capsule colliders

### Compound Rigid Bodies

Multiple colliders can be attached to a single rigid body.

This allows more complex collision shapes to be assembled from simpler primitives while sharing a common transform and physical state.

The engine also supports recentering the body's center of mass based on the attached colliders' volumes, adjusting local collider positions to preserve their world-space placement.

### Kinematic Controllers

The engine includes a kinematic controller system for moving physics bodies along target positions and paths.

Controllers support:

- Target-based movement
- Configurable maximum speed
- Acceleration-based steering
- Stopping distances
- Path following
- Looping and reverse traversal
- Optional path confinement
- Kinematic interaction with dynamic rigid bodies

Kinematic bodies can interact with dynamic bodies while remaining under controller-driven movement rather than ordinary force-based simulation.

### Collision Events and Triggers

The simulation provides collision event callbacks that allow applications to respond to changes in contact state.

Three event types are supported:

- **Enter** — a new contact pair is detected.
- **Stay** — an existing contact pair continues.
- **Exit** — a previously detected contact pair is no longer present.

Callbacks provide the contact manifold and the other participating rigid body.

Trigger bodies can also be used to detect overlaps without applying normal collision resolution.

### Physics Queries

The engine exposes physics queries for interacting with the simulation.

- Raycasting
- Closest-hit information
- Surface contact information
- Collision normals
- Distance queries

---

## Example

```cpp
GBSimulation simulation;

GBBody* pBody = simulation.createBody();

GBSphereCollider* pSphere =
    simulation.attachSphereCollider(pBody, 0.5f);

while (running)
{
    simulation.step(dt);
}
```

## Unreal Engine Integration

GravityBall Physics has been integrated into Unreal Engine.

The integration uses the physics engine for simulation while Unreal Engine handles rendering.

## License

GravityBallPhysics, including its Unreal Engine integration and demo code, is licensed under the [MIT License](LICENSE).

The separate GravityBall game and its assets are not included under this license.

Copyright © 2026 Xavier Knoll.
