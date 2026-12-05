# PhantomX hexapod

Open `PhantomX.usdz` in a USD viewer or reference its default prim into a Z-up, metre-scale scene. The asset's default prim is `/PhantomX` and its floating articulation starts at `/PhantomX/base`. It starts in a neutral pose with the body origin at 0.18 m. Add the receiving scene's physics context and ground plane to simulate it. The Antioch scenario supplies both, along with a gait controller and cameras.

The package preserves the evaluated model's 18 angular drives, 19 rigid bodies, 19 colliders, 25 visual meshes and 1.560 kg assigned mass. Its 2 mm PhysX contact offset and zero rest offset are embedded. The simulation uses approximate contact shapes and inertia. This file stores the robot in its initial pose. The scenario videos show the controller and physics in action.

The original meshes and URDF are by Génération Robots and HumaRobotics, distributed under their Simplified BSD license. This package adapts the geometry, joints and masses from commit `2a94615e6f4ac1bac4f4c69e621765bad28048cc`. The pinned source is linked below and the license accompanies the USDZ. [Upstream source](https://github.com/HumaRobotics/phantomx_description/tree/2a94615e6f4ac1bac4f4c69e621765bad28048cc)
