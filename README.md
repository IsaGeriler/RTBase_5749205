# RTBase - Multithreaded Physically Based Renderer (C++)

![A stream of water pouring into a glass, with ice cubes on a reflective surface](Images/GlassOfWater128SPP.png)

*Glass of Water at 128 samples per pixel (SPP). The scene uses a glass BSDF for reflection and refraction alongside a Trowbridge–Reitz (GGX) conductor.*

## Overview

I extended [MSCGamesTom/RTBase](https://github.com/MSCGamesTom/RTBase) for the University of Warwick’s **Advanced Computer Graphics** module (WM9M3). I added **light tracing** and **instant radiosity** alongside **path tracing** so I could compare all three integrators on the same scenes.

My work also covers glass, metals and layered materials, importance sampling for environment maps, and CPU acceleration with a binned SAH bounding volume hierarchy. I integrated Intel Open Image Denoise to explore how much detail survives at lower sample counts.

**Kitchen benchmark.** On an Intel Core Ultra 9 275HX, one rendering pass took about **29 seconds** sequentially and **2 seconds** with multithreaded 32 × 32 tiles. That’s roughly a **14.5× speedup**.

[Integrator comparison](#integrator-comparison) · [Build and run](#build-and-run) · [Implementation](#implementation) · [Denoising](#denoising) · [Material renders](#material-renders) · [Project structure](#project-structure)

## Integrator comparison

I used the same Cornell Box scene for all three integrators.

| Path tracing | Light tracing | Instant radiosity |
|:---:|:---:|:---:|
| ![Cornell Box rendered with path tracing](Images/CornellBoxPT.png) | ![Cornell Box rendered with light tracing](Images/CornellBoxLT.png) | ![Cornell Box rendered with instant radiosity](Images/CornellBoxIR.png) |
| Trace paths from the camera. | Connect light paths to the camera. | Estimate indirect light with virtual point lights. |

The front face of the shorter box shows more grain in the light tracing result and appears darker with instant radiosity.

## Build and run

Use **Windows x64** with **Visual Studio 2022**, the **Desktop development with C++** workload, MSVC v143 and the Windows SDK. The repository includes [Intel Open Image Denoise (OIDN)](OIDN/) and the [scene assets](Scenes/).

1. Open [RTBase.sln](RTBase.sln), select **Release | x64** and build the solution.
2. Open PowerShell in the repository root so the renderer can resolve the relative scene paths.
3. Run the following command to render the opening image.

```powershell
.\x64\Release\RTBase.exe -scene Scenes/glass-of-water -SPP 128 -outputFilename GlassOfWater.hdr
```

At 128 SPP, the renderer saves **`GlassOfWater.png`** in the working directory and exits. Press **P** during rendering to save the HDR image using the supplied `.hdr` filename. Press **L** to save a PNG at the current sample count.

If the executable cannot find an OIDN runtime library, copy the DLLs from [OIDN/bin](OIDN/bin/) into the directory containing `RTBase.exe`.

### Command-line options

| Argument | Default | Purpose |
| --- | --- | --- |
| `-scene` | `Scenes/car2` | Directory containing `scene.json` and its assets |
| `-SPP` | `128` | Target sample count before automatic PNG export |
| `-outputFilename` | `GI.hdr` | HDR filename and base name for PNG export |

Use **W / A / S / D** to move the camera and **E / Q** to move up or down. Camera movement resets accumulation. Press **Esc** to exit early.

### Select a rendering mode

Set the local `renderMode` variable in `RayTracer::render()` in [Renderer.h](RTBase/Renderer.h) and rebuild. The default is `1`.

| Mode | Algorithm | Execution |
|:---:| --- | --- |
| `0` | Path tracing | Sequential |
| `1` | Path tracing | Multithreaded |
| `2` | Path tracing with OIDN | Multithreaded |
| `3` | Light tracing | Sequential |
| `4` | Instant radiosity | Sequential |
| `5` | Instant radiosity | Multithreaded |

For the Cornell Box comparison, use `-scene Scenes/cornell-box` with modes `1`, `3` and `5`. Give each run a different output filename. Light tracing and instant radiosity currently emit paths from area lights only.

## Implementation

### Light transport and sampling

- **Path tracing** follows camera rays through successive BSDF samples. Direct lighting uses the power heuristic from multiple importance sampling (MIS) to weight light samples against the BSDF sampling density. Russian roulette limits path length from depth three onwards.
- **Light tracing** samples area lights by power, traces paths into the scene and projects visible vertices onto the image plane. Camera connections account for visibility, geometry and sensor importance.
- **Instant radiosity** uses a Halton sequence to sample light paths. The first pass stores virtual point lights (VPLs) at surface interactions. The second pass evaluates their contributions at visible surfaces.
- **Environment lighting** uses a two-dimensional distribution over latitude–longitude map texels. Weighting luminance by the sine of the polar angle accounts for the smaller solid angle covered by texels near the poles.

### Materials

- **Glass** uses dielectric Fresnel equations to choose reflection or refraction and handles total internal reflection.
- **GGX conductors** use a Cook–Torrance BRDF with conductor Fresnel and Smith masking-shadowing. The sampler draws microfacet normals from the isotropic GGX distribution weighted by projected area.
- **Layered materials** model refraction through a coating and apply Beer’s law to attenuate light along its path through the layer.
- **Diffuse, Oren–Nayar, mirror and plastic** cover Lambertian reflection, rough diffuse reflection, perfect specular reflection and a Phong lobe over a diffuse base.

### CPU performance

The **bounding volume hierarchy (BVH)** groups triangle centroids into 32 bins per axis. The builder uses the surface area heuristic (SAH) to compare candidate splits against the cost of keeping a leaf. It partitions triangle indices so the geometry itself stays in place.

For **tile-based rendering**, each worker claims the next 32 × 32 tile from an atomic counter. Workers that finish a tile early can immediately pick up another. The Kitchen timing above measures one pass through the image. A complete 128 SPP path-traced render accumulates 128 passes.

## Denoising

In mode `2`, the renderer records albedo and shading normals in two extra image buffers, or arbitrary output variables (AOVs). OIDN’s RT filter uses these passes to guide denoising on the CPU before tone mapping.

| 128 SPP · Raw | 16 SPP · Denoised with OIDN |
|:---:|:---:|
| ![Bathroom at 128 SPP](Images/Bathroom128SPP.png) | ![Bathroom at 16 SPP with OIDN](Images/Bathroom16SPPDenoised.png) |
| ![Kitchen at 128 SPP](Images/Kitchen128SPP.png) | ![Kitchen at 16 SPP with OIDN](Images/Kitchen16SPPDenoised.png) |
| ![Classroom at 128 SPP](Images/Classroom128SPP.png) | ![Classroom at 16 SPP with OIDN](Images/Classroom16SPPDenoised.png) |
| ![Šibenik at 128 SPP](Images/Sibenik128SPP.png) | ![Šibenik at 16 SPP with OIDN](Images/Sibenik16SPPDenoised.png) |

*From top to bottom, the scenes are Bathroom, Kitchen, Classroom and Šibenik. The last two use environment lighting.*

The denoised images use one eighth of the samples per pixel. The Kitchen walls show how much grain disappears, while the edges of the Classroom desks show where denoising can soften fine detail.

## Material renders

### Layered car paint

![Car rendered with a layered BSDF at 128 SPP](Images/Car128SPP.png)

*Car at 128 SPP. The coating attenuates light according to the distance it travels through the layer.*

### Materials under environment lighting

![Six spheres demonstrating rough diffuse, metallic, glossy, glass and mirror materials under the same environment map](Images/MaterialsScene128SPP.png)

*From left to right, the spheres use Oren–Nayar, GGX conductor, Phong plastic, glass, mirror and Oren–Nayar materials. All six share the same environment map at 128 SPP.*

## Project structure

| Source | Responsibility |
| --- | --- |
| [Main.cpp](RTBase/Main.cpp) | Command-line arguments, camera controls, render loop and export |
| [Renderer.h](RTBase/Renderer.h) | Integrators, tile scheduling, auxiliary passes and OIDN integration |
| [Materials.h](RTBase/Materials.h) | BSDF evaluation, sampling and probability densities |
| [Sampling.h](RTBase/Sampling.h) | Random and Halton samplers, tabulated probability distributions |
| [Geometry.h](RTBase/Geometry.h) | Triangle intersections, bounding boxes and BVH construction |
| [Lights.h](RTBase/Lights.h) | Light sources and environment map sampling |
| [Scene.h](RTBase/Scene.h) · [SceneLoader.h](RTBase/SceneLoader.h) | Scene representation, camera and asset loading |
| [Imaging.h](RTBase/Imaging.h) | Film accumulation, tone mapping and image storage |
| [Core.h](RTBase/Core.h) | Maths and shared utilities |
| [GEMLoader.h](RTBase/GEMLoader.h) · [GamesEngineeringBase.h](RTBase/GamesEngineeringBase.h) | Mesh loading, window management and input |
