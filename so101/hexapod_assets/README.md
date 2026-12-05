# PhantomX model for Isaac Sim

The six legs each have actuated coxa, thigh and tibia joints. The free-floating model has 19 rigid bodies and 18 revolute joints. Total assigned mass is 1.560 kg. Forward is +X, left is +Y, and up is +Z. With all joint angles at zero, the foot contact points are about 0.174 m below the chassis origin.

HumaRobotics and Génération Robots published the original PhantomX URDF and STL meshes under the Simplified BSD License. This adaptation uses commit `2a94615e6f4ac1bac4f4c69e621765bad28048cc`. [Upstream model](https://github.com/HumaRobotics/phantomx_description/tree/2a94615e6f4ac1bac4f4c69e621765bad28048cc) · [License](LICENSE.phantomx)

The adaptation preserves the URDF joint transforms, joint position limits, torque caps and link masses. It merges each fixed pair of coxa brackets. The visual meshes come from `body.STL`, `connect.STL`, `thigh_l.STL` and `tibia_l.STL`. The NPZ stores indexed triangles after quadric decimation to approximately 16,000, 3,500, 5,500 and 6,500 triangles respectively. Colors distinguish link groups.

Collision boxes and rounded capsules approximate the chassis, legs and foot tips. PhysX computes inertia from these shapes and the assigned masses. Friction and servo gains are simulation assumptions. The model contains no onboard sensors, backlash, thermal or electrical model. Stock URDF velocity limits are not enforced by this adapter.

The scenario calls `add_hexapod(stage)` to build the articulation from this directory. The returned root body path is `/World/Hexapod/base`. All model data is local to the project.
