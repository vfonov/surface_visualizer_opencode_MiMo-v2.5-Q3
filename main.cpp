#include <iostream>
#include <string>
#include <vector>
#include <map>
#include <set>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <algorithm>
#include <limits>
#include <numeric>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <igl/marching_cubes.h>
#include <igl/grid.h>
#include <igl/per_face_normals.h>
#include <igl/AABB.h>
#include <igl/stb/write_image.h>

extern "C" {
#include "nifti1_io.h"
}

struct Surface {
    int label;
    Eigen::MatrixXd V;
    Eigen::MatrixXi F;
    Eigen::MatrixXd N;
    Eigen::Vector4d color; // RGBA
    igl::AABB<Eigen::MatrixXd, 3>* tree;
};

struct CutPlane {
    Eigen::Vector3d normal;
    double distance;
    bool enabled;
};

struct Camera {
    Eigen::Vector3d eye;
    Eigen::Vector3d center;
    Eigen::Vector3d up;
    double fov;
    int width;
    int height;
};

struct CLIOptions {
    std::string input;
    std::string output;
    std::map<int, Eigen::Vector4d> labels;
    CutPlane cut_plane;
    int width;
    int height;
    double fov;
    Eigen::Vector3d camera_pos;
    Eigen::Vector3d look_at;
    bool camera_specified;
    bool look_at_specified;
};

void print_usage(const char* prog) {
    std::cerr << "Usage: " << prog << " [options]" << std::endl;
    std::cerr << "  --input <file>              Input NIfTI file (.nii.gz)" << std::endl;
    std::cerr << "  --output <file>             Output PNG file" << std::endl;
    std::cerr << "  --label <id> <R> <G> <B> <A>   Color for a label (repeatable)" << std::endl;
    std::cerr << "  --cut-plane <nx> <ny> <nz> <d>  Cut plane (normal + distance from center)" << std::endl;
    std::cerr << "  --camera <x> <y> <z>        Camera position (default: auto)" << std::endl;
    std::cerr << "  --look-at <x> <y> <z>       Look-at point (default: 0,0,0)" << std::endl;
    std::cerr << "  --width <w>                 Image width (default: 800)" << std::endl;
    std::cerr << "  --height <h>                Image height (default: 600)" << std::endl;
    std::cerr << "  --fov <fov>                 Field of view in degrees (default: 60)" << std::endl;
}

CLIOptions parse_args(int argc, char* argv[]) {
    CLIOptions opts;
    opts.width = 800;
    opts.height = 600;
    opts.fov = 60.0;
    opts.cut_plane.enabled = false;
    opts.camera_specified = false;
    opts.look_at_specified = false;

    for (int i = 1; i < argc; i++) {
        if (std::string(argv[i]) == "--input" && i + 1 < argc) {
            opts.input = argv[++i];
        } else if (std::string(argv[i]) == "--output" && i + 1 < argc) {
            opts.output = argv[++i];
        } else if (std::string(argv[i]) == "--label" && i + 5 < argc) {
            int id = std::atoi(argv[++i]);
            double r = std::atof(argv[++i]);
            double g = std::atof(argv[++i]);
            double b = std::atof(argv[++i]);
            double a = std::atof(argv[++i]);
            Eigen::Vector4d color(r, g, b, a);
            opts.labels[id] = color;
        } else if (std::string(argv[i]) == "--cut-plane" && i + 4 < argc) {
            double nx = std::atof(argv[++i]);
            double ny = std::atof(argv[++i]);
            double nz = std::atof(argv[++i]);
            double d = std::atof(argv[++i]);
            opts.cut_plane.normal = Eigen::Vector3d(nx, ny, nz).normalized();
            opts.cut_plane.distance = d;
            opts.cut_plane.enabled = true;
        } else if (std::string(argv[i]) == "--camera" && i + 3 < argc) {
            double x = std::atof(argv[++i]);
            double y = std::atof(argv[++i]);
            double z = std::atof(argv[++i]);
            opts.camera_pos = Eigen::Vector3d(x, y, z);
            opts.camera_specified = true;
        } else if (std::string(argv[i]) == "--look-at" && i + 3 < argc) {
            double x = std::atof(argv[++i]);
            double y = std::atof(argv[++i]);
            double z = std::atof(argv[++i]);
            opts.look_at = Eigen::Vector3d(x, y, z);
            opts.look_at_specified = true;
        } else if (std::string(argv[i]) == "--width" && i + 1 < argc) {
            opts.width = std::atoi(argv[++i]);
        } else if (std::string(argv[i]) == "--height" && i + 1 < argc) {
            opts.height = std::atoi(argv[++i]);
        } else if (std::string(argv[i]) == "--fov" && i + 1 < argc) {
            opts.fov = std::atof(argv[++i]);
        }
    }

    return opts;
}

// Read NIfTI volume and return voxel data as int
std::vector<int> read_nifti(const std::string& filename, int& nx, int& ny, int& nz,
                            float& dx, float& dy, float& dz) {
    nifti_image* nim = nifti_image_read(filename.c_str(), 1);
    if (!nim) {
        std::cerr << "Error: Could not read NIfTI file: " << filename << std::endl;
        exit(1);
    }

    nx = nim->nx;
    ny = nim->ny;
    nz = nim->nz;
    dx = nim->dx;
    dy = nim->dy;
    dz = nim->dz;

    std::cout << "NIfTI file: " << filename << std::endl;
    std::cout << "  Dimensions: " << nx << " x " << ny << " x " << nz << std::endl;
    std::cout << "  Voxel size: " << dx << " x " << dy << " x " << dz << " mm" << std::endl;
    std::cout << "  Data type: " << nim->datatype << std::endl;

    size_t nvox = nim->nvox;
    std::vector<int> data(nvox);

    // Convert voxel data to int based on datatype
    switch (nim->datatype) {
        case DT_UNSIGNED_CHAR: {  // DT_UINT8 = 2
            unsigned char* p = static_cast<unsigned char*>(nim->data);
            for (size_t i = 0; i < nvox; i++) data[i] = p[i];
            break;
        }
        case DT_SIGNED_SHORT: {  // DT_INT16 = 4
            short* p = static_cast<short*>(nim->data);
            for (size_t i = 0; i < nvox; i++) data[i] = p[i];
            break;
        }
        case DT_SIGNED_INT: {  // DT_INT32 = 8
            int* p = static_cast<int*>(nim->data);
            for (size_t i = 0; i < nvox; i++) data[i] = p[i];
            break;
        }
        case DT_FLOAT: {  // DT_FLOAT32 = 16
            float* p = static_cast<float*>(nim->data);
            for (size_t i = 0; i < nvox; i++) data[i] = static_cast<int>(p[i]);
            break;
        }
        case DT_DOUBLE: {  // DT_FLOAT64 = 64
            double* p = static_cast<double*>(nim->data);
            for (size_t i = 0; i < nvox; i++) data[i] = static_cast<int>(p[i]);
            break;
        }
        default:
            std::cerr << "Unsupported NIfTI datatype: " << nim->datatype << std::endl;
            nifti_image_free(nim);
            exit(1);
    }

    nifti_image_free(nim);
    return data;
}

// Extract surfaces for each label
std::vector<Surface> extract_surfaces(
    const std::vector<int>& volume_data,
    int nx, int ny, int nz,
    float dx, float dy, float dz,
    const std::map<int, Eigen::Vector4d>& label_colors) {

    std::vector<Surface> surfaces;

    // Find all unique labels
    std::set<int> labels;
    for (int v : volume_data) {
        if (v != 0) labels.insert(v);
    }

    // For each label, create a binary volume and extract isosurface
    for (int label : labels) {
        auto it = label_colors.find(label);
        if (it == label_colors.end()) {
            std::cout << "  Skipping label " << label << " (no color specified)" << std::endl;
            continue;
        }

        std::cout << "  Extracting surface for label " << label << "..." << std::endl;

        // Create binary scalar field
        Eigen::VectorXd S(nx * ny * nz);
        for (int z = 0; z < nz; z++) {
            for (int y = 0; y < ny; y++) {
                for (int x = 0; x < nx; x++) {
                    int idx = x + y * nx + z * nx * ny;
                    S(idx) = (volume_data[idx] == label) ? 1.0 : 0.0;
                }
            }
        }

        // Create grid vertices with physical coordinates
        Eigen::Vector3i res(nx, ny, nz);
        Eigen::MatrixXd GV;
        igl::grid(res, GV);

        // Scale grid to physical coordinates (centered at origin)
        for (int i = 0; i < GV.rows(); i++) {
            GV(i, 0) = (GV(i, 0) * (nx - 1) - (nx - 1) / 2.0) * dx;
            GV(i, 1) = (GV(i, 1) * (ny - 1) - (ny - 1) / 2.0) * dy;
            GV(i, 2) = (GV(i, 2) * (nz - 1) - (nz - 1) / 2.0) * dz;
        }

        // Extract isosurface
        Eigen::MatrixXd V;
        Eigen::MatrixXi F;
        igl::marching_cubes(S, GV, nx, ny, nz, 0.5, V, F);

        if (V.rows() == 0) {
            std::cout << "  No surface found for label " << label << std::endl;
            continue;
        }

        // Compute face normals
        Eigen::MatrixXd N;
        igl::per_face_normals(V, F, N);

        // Build AABB tree
        igl::AABB<Eigen::MatrixXd, 3>* tree = new igl::AABB<Eigen::MatrixXd, 3>();
        tree->init(V, F);

        Surface surf;
        surf.label = label;
        surf.V = V;
        surf.F = F;
        surf.N = N;
        surf.color = it->second;
        surf.tree = tree;

        surfaces.push_back(surf);

        std::cout << "  Surface " << label << ": " << V.rows() << " vertices, "
                  << F.rows() << " faces" << std::endl;
    }

    return surfaces;
}

// Phong shading for a hit
Eigen::Vector3d compute_shading(
    const Eigen::Vector3d& hit_point,
    const Eigen::Vector3d& face_normal,
    const Eigen::Vector4d& color,
    const Eigen::Vector3d& light_dir) {
    
    double ambient = 0.3;
    double diffuse = 0.7;
    
    Eigen::Vector3d normal = face_normal.normalized();
    double dot = normal.dot(light_dir);
    if (dot < 0) dot = 0;
    
    Eigen::Vector3d shaded;
    shaded(0) = color(0) * (ambient + diffuse * dot);
    shaded(1) = color(1) * (ambient + diffuse * dot);
    shaded(2) = color(2) * (ambient + diffuse * dot);
    
    return shaded;
}

// Main ray-tracing function
void render(const Camera& camera,
            const std::vector<Surface>& surfaces,
            const CutPlane& cut_plane,
            Eigen::Matrix<unsigned char, Eigen::Dynamic, Eigen::Dynamic>& R,
            Eigen::Matrix<unsigned char, Eigen::Dynamic, Eigen::Dynamic>& G,
            Eigen::Matrix<unsigned char, Eigen::Dynamic, Eigen::Dynamic>& B,
            Eigen::Matrix<unsigned char, Eigen::Dynamic, Eigen::Dynamic>& A) {

    int width = camera.width;
    int height = camera.height;
    R.resize(width, height);
    G.resize(width, height);
    B.resize(width, height);
    A.resize(width, height);

    // Initialize to white background
    R.setConstant(255);
    G.setConstant(255);
    B.setConstant(255);
    A.setConstant(255);

    // Camera setup
    Eigen::Vector3d forward = (camera.center - camera.eye).normalized();
    Eigen::Vector3d right = forward.cross(camera.up).normalized();
    Eigen::Vector3d up = right.cross(forward).normalized();

    double aspect = static_cast<double>(width) / height;
    double fov_rad = camera.fov * M_PI / 180.0;
    double tan_half_fov = std::tan(fov_rad / 2.0);

    // Light direction (from camera position)
    Eigen::Vector3d light_dir = -forward;

    // Sort surfaces by distance to camera (back to front)
    std::vector<int> sorted_indices(surfaces.size());
    std::iota(sorted_indices.begin(), sorted_indices.end(), 0);
    std::sort(sorted_indices.begin(), sorted_indices.end(),
              [&](int a, int b) {
                  Eigen::Vector3d mean_a = surfaces[a].V.colwise().mean();
                  Eigen::Vector3d mean_b = surfaces[b].V.colwise().mean();
                  double da = (mean_a - camera.eye).squaredNorm();
                  double db = (mean_b - camera.eye).squaredNorm();
                  return da > db;
              });

    std::cout << "Rendering " << width << "x" << height << " image..." << std::endl;

    for (int j = 0; j < height; j++) {
        if (j % 50 == 0) {
            std::cout << "  Progress: " << j << "/" << height << " rows" << std::endl;
        }
        for (int i = 0; i < width; i++) {
            // Compute ray direction
            double u = (2.0 * (i + 0.5) / width - 1.0) * aspect * tan_half_fov;
            double v = (2.0 * (j + 0.5) / height - 1.0) * tan_half_fov;

            Eigen::Vector3d ray_dir = (forward + u * right + v * up).normalized();

            // Compositing buffer (RGBA)
            double cr = 1.0, cg = 1.0, cb = 1.0, ca = 1.0;

            for (int si : sorted_indices) {
                const Surface& surf = surfaces[si];

                // Check AABB intersection
                Eigen::RowVector3d origin = camera.eye.transpose();
                Eigen::RowVector3d dir = ray_dir.transpose();

                igl::Hit<double> hit;
                if (!surf.tree->intersect_ray(surf.V, surf.F, origin, dir, hit)) {
                    continue;
                }

                // Compute hit point
                Eigen::RowVector3d hit_point = origin + hit.t * dir;

                // Check cut plane
                if (cut_plane.enabled) {
                    double dist = cut_plane.normal.dot(hit_point.transpose()) - cut_plane.distance;
                    if (dist < 0) continue;
                }

                // Get face normal
                Eigen::RowVector3d normal = surf.N.row(hit.id).normalized();

                // Compute shading
                Eigen::Vector3d hit_pt = hit_point.transpose();
                Eigen::Vector3d face_n = normal.transpose();
                Eigen::Vector3d shaded = compute_shading(hit_pt, face_n, surf.color, light_dir);

                // Alpha compositing
                double src_a = surf.color(3);
                cr = shaded(0) * src_a + cr * (1.0 - src_a);
                cg = shaded(1) * src_a + cg * (1.0 - src_a);
                cb = shaded(2) * src_a + cb * (1.0 - src_a);
                ca = src_a + ca * (1.0 - src_a);

                if (ca >= 0.999) break;
            }

            // Convert to unsigned char
            R(i, j) = static_cast<unsigned char>(std::min(255.0, std::max(0.0, cr * 255.0)));
            G(i, j) = static_cast<unsigned char>(std::min(255.0, std::max(0.0, cg * 255.0)));
            B(i, j) = static_cast<unsigned char>(std::min(255.0, std::max(0.0, cb * 255.0)));
            A(i, j) = static_cast<unsigned char>(std::min(255.0, std::max(0.0, ca * 255.0)));
        }
    }

    std::cout << "Rendering complete." << std::endl;
}

int main(int argc, char* argv[]) {
    CLIOptions opts = parse_args(argc, argv);

    if (opts.input.empty() || opts.output.empty()) {
        print_usage(argv[0]);
        return 1;
    }

    if (opts.labels.empty()) {
        std::cerr << "Error: No labels specified" << std::endl;
        return 1;
    }

    // Read NIfTI volume
    int nx, ny, nz;
    float dx, dy, dz;
    std::vector<int> volume = read_nifti(opts.input, nx, ny, nz, dx, dy, dz);

    // Extract surfaces
    std::vector<Surface> surfaces = extract_surfaces(volume, nx, ny, nz, dx, dy, dz, opts.labels);

    if (surfaces.empty()) {
        std::cerr << "Error: No surfaces extracted" << std::endl;
        return 1;
    }

    // Setup camera
    Camera camera;
    camera.width = opts.width;
    camera.height = opts.height;
    camera.fov = opts.fov;

    // Compute volume bounds
    double half_x = (nx - 1) / 2.0 * dx;
    double half_y = (ny - 1) / 2.0 * dy;
    double half_z = (nz - 1) / 2.0 * dz;
    double diag = std::sqrt(half_x * half_x + half_y * half_y + half_z * half_z);

    camera.center = opts.look_at_specified ? opts.look_at : Eigen::Vector3d(0, 0, 0);
    camera.eye = opts.camera_specified ? opts.camera_pos : Eigen::Vector3d(1, 1, 1).normalized() * diag * 2.0;
    camera.up = Eigen::Vector3d(0, 1, 0);

    std::cout << "Camera position: " << camera.eye.transpose() << std::endl;
    std::cout << "Camera center: " << camera.center.transpose() << std::endl;

    // Render
    Eigen::Matrix<unsigned char, Eigen::Dynamic, Eigen::Dynamic> R, G, B, A;
    render(camera, surfaces, opts.cut_plane, R, G, B, A);

    // Save image
    igl::stb::write_image(opts.output, R, G, B, A);
    std::cout << "Image saved to " << opts.output << std::endl;

    // Cleanup
    for (auto& surf : surfaces) {
        delete surf.tree;
    }

    return 0;
}