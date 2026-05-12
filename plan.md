# Plan: 3D Surface Visualization from NIfTI Volume via Ray-Tracing

## Overview
Build a standalone C++ program that reads NIfTI volumes, extracts surfaces via marching cubes, and renders them using custom software ray-tracing. No OpenGL/GPU required.

## File Structure
```
/app/
├── CMakeLists.txt          # Build configuration
├── main.cpp                # Entry point, CLI, ray-tracing engine
├── nifti/                  # NIfTI C library (already present)
├── libigl/                 # libigl header-only (already present)
└── build/                  # Build directory
```

## Dependencies (via CMake)
- **libigl**: core + stb (for image writing). Disable OpenGL, GLFW, embree, imgui.
- **nifti**: C library compiled directly in CMakeLists.txt
- **stb**: Fetched via FetchContent (libigl's recipe handles this)

## Implementation Steps

### Step 1: CMakeLists.txt
- Set C++17 standard
- Add `libigl/` as subdirectory
- Disable all libigl modules except `core` and `stb` (no OpenGL, GLFW, embree)
- Add nifti library as a static library from `nifti/nifti1_io.c`, `nifti/znzlib.c`
- Link against `igl::core`, `igl::stb`, and the nifti library
- Set `LIBIGL_BUILD_TESTS OFF` and `LIBIGL_BUILD_TUTORIALS OFF`

### Step 2: NIfTI Reader (in main.cpp)
- Use `nifti_image_read()` to load the volume
- Extract voxel data as integer labels (handle different datatypes: `DT_SCHAR`, `DT_SHORT`, `DT_INT`, `DT_FLOAT`, etc.)
- Get voxel dimensions (`nx`, `ny`, `nz`) and voxel sizes (`dx`, `dy`, `dz`)
- Compute the volume's physical bounds (center at origin, extents based on dimensions × voxel sizes)

### Step 3: Surface Extraction via Marching Cubes
- For each non-zero label in the volume:
  - Create a scalar field (binary: 1 for this label, 0 otherwise)
  - Build a grid of vertex positions using `igl::grid()` with appropriate scaling
  - Call `igl::marching_cubes()` with isovalue = 0.5
  - Compute face normals via `igl::per_face_normals()`
  - Build an `igl::AABB` tree for the mesh
- Store all surfaces with their colors (RGBA) and AABB trees

### Step 4: Camera & Ray-Tracing Setup
- **Camera position**: Place the camera at a distance from the volume center (e.g., 2× the volume's diagonal) along a fixed direction (e.g., from (1,1,1) looking at origin)
- **Perspective projection**: Compute pixel rays using a standard pinhole camera model:
  - Ray origin: camera position
  - Ray direction: normalized vector from camera through each pixel
- **Field of view**: Standard 60° (configurable)
- **Resolution**: Configurable image width × height

### Step 5: Ray-Tracing Engine (per pixel)
For each pixel:
1. Cast a ray from camera through the pixel
2. For each surface (sorted by label, front-to-back based on cut plane):
   a. Check ray-AABB intersection (early exit)
   b. Check ray-mesh intersection using `igl::AABB::intersect_ray()`
   c. If hit:
      - Check if the hit is behind the cut plane (discard if so)
      - Compute face normal at the hit point
      - Apply Phong shading: ambient + diffuse (light from camera direction)
      - Apply RGBA color with alpha blending (back-to-front compositing)
3. Store the final pixel color

### Step 6: Cut Plane Implementation
- The cut plane is defined by a normal vector and distance from the volume center
- For each ray hit:
  - Compute the signed distance from the hit point to the plane
  - If the hit is behind the plane (relative to the camera), discard it
- This allows viewing internal structures by cutting away the front part

### Step 7: Semi-Transparency & Compositing
- Process surfaces from back to front (relative to the camera)
- For each hit with alpha < 1.0:
  - Blend the color with the current accumulated color
  - Use standard alpha compositing: `C_out = C_src * A_src + C_dst * (1 - A_src)`
- This ensures underlying structures are visible through semi-transparent surfaces

### Step 8: CLI Interface
Command-line arguments:
```
--input <file>              Input NIfTI file (.nii.gz)
--output <file>             Output PNG file
--label <id> <R> <G> <B> <A>   Color for a label (repeatable)
--cut-plane <nx> <ny> <nz> <d>  Cut plane (normal + distance from center)
--width <w>                 Image width (default: 800)
--height <h>                Image height (default: 600)
--fov <fov>                 Field of view in degrees (default: 60)
```

### Step 9: Testing with Example Data
- **Example 1**: sphere.nii.gz (label 1, color 0.7,0.7,0.7,1.0)
- **Example 2**: sphere_cube.nii.gz (label 1: sphere 0.8,0.5,0.5,1.0; label 2: cube 0.4,0.4,0.8,0.3)
- **Example 3**: brain.nii.gz (label 2: gray matter, label 3: white matter, label 4: hippocampus, with cut plane)

## Key Design Decisions

1. **Custom ray-tracer over embree**: The embree module requires OpenGL/system dependencies. We'll use libigl's built-in `AABB` tree for efficient ray-mesh intersection, which is header-only and doesn't require any external dependencies.

2. **Alpha compositing**: Back-to-front sorting based on distance to camera. For each surface, we check if it's behind the cut plane relative to the camera, and discard those hits.

3. **Simple Phong shading**: Ambient + diffuse (no specular) for simplicity and to avoid complex light calculations.

4. **Reproducibility**: Fixed camera position and direction. No random elements.

5. **Performance**: AABB tree for each surface provides O(log n) ray intersection. For each pixel, we iterate over all surfaces and check intersections.

## Risks & Mitigations
- **Performance**: Brute-force ray-tracing may be slow for large volumes. We can optimize by early termination when alpha reaches 1.0 and by using AABB trees for each surface.
- **Memory**: Large volumes (e.g., brain) may require careful memory management. We'll load the data once and create surface meshes in memory.
- **Edge cases**: Empty surfaces (no voxels of a label), degenerate meshes (marching cubes artifacts). We'll add checks for these.