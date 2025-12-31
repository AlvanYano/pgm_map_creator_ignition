/**
 * @file pgm_map_creator_plugin.cpp
 * @brief Ignition Gazebo System Plugin untuk generate PGM map
 * 
 * Plugin ini melakukan ray casting dari ketinggian tertentu untuk scan
 * area world dan menghasilkan occupancy grid map dalam format PGM.
 * 
 * SUPPORT:
 * - Basic shapes (Box, Cylinder, Sphere)
 * - STL Mesh files (binary & ASCII)
 * 
 * Cara kerja:
 * 1. Load plugin di world SDF
 * 2. Scan area dari ketinggian (scan_height) ke bawah
 * 3. Jika ray hit obstacle → pixel hitam (occupied)
 * 4. Jika ray tidak hit → pixel putih (free)
 * 5. Save ke file PGM + YAML
 */

#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/World.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/gazebo/components/Visual.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>

#include <ignition/plugin/Register.hh>
#include <ignition/common/Console.hh>
#include <ignition/common/Mesh.hh>
#include <ignition/common/SubMesh.hh>
#include <ignition/common/MeshManager.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/math/Triangle3.hh>
#include <ignition/math/AxisAlignedBox.hh>

#include <sdf/sdf.hh>

#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <algorithm>
#include <cstring>

namespace pgm_map_creator
{

/// \brief Struktur untuk menyimpan triangle dari mesh
struct Triangle
{
    ignition::math::Vector3d v0, v1, v2;
    ignition::math::Vector3d normal;
};

/// \brief Struktur untuk menyimpan data mesh yang sudah di-transform ke world frame
struct MeshData
{
    std::vector<Triangle> triangles;
    ignition::math::AxisAlignedBox boundingBox;
    std::string name;
};

/// \brief Plugin untuk generate PGM map dari Ignition Gazebo world
class PgmMapCreatorPlugin :
    public ignition::gazebo::System,
    public ignition::gazebo::ISystemConfigure,
    public ignition::gazebo::ISystemPostUpdate
{
public:
    PgmMapCreatorPlugin() = default;
    ~PgmMapCreatorPlugin() override = default;

    /// \brief Configure plugin dari SDF
    void Configure(const ignition::gazebo::Entity &_entity,
                   const std::shared_ptr<const sdf::Element> &_sdf,
                   [[maybe_unused]] ignition::gazebo::EntityComponentManager &_ecm,
                   [[maybe_unused]] ignition::gazebo::EventManager &_eventMgr) override
    {
        ignmsg << "=== PGM Map Creator Plugin (STL Support) ===" << std::endl;
        ignmsg << "Configuring..." << std::endl;

        worldEntity_ = _entity;

        // ===== Parse SDF Parameters =====
        if (_sdf->HasElement("output_path"))
            outputPath_ = _sdf->Get<std::string>("output_path");
        ignmsg << "  Output path: " << outputPath_ << std::endl;

        if (_sdf->HasElement("map_name"))
            mapName_ = _sdf->Get<std::string>("map_name");
        ignmsg << "  Map name: " << mapName_ << std::endl;

        if (_sdf->HasElement("resolution"))
            resolution_ = _sdf->Get<double>("resolution");
        ignmsg << "  Resolution: " << resolution_ << " m/pixel" << std::endl;

        if (_sdf->HasElement("scan_height"))
            scanHeight_ = _sdf->Get<double>("scan_height");
        ignmsg << "  Scan height: " << scanHeight_ << " m" << std::endl;

        if (_sdf->HasElement("area_width"))
            areaWidth_ = _sdf->Get<double>("area_width");
        if (_sdf->HasElement("area_height"))
            areaHeight_ = _sdf->Get<double>("area_height");
        ignmsg << "  Scan area: " << areaWidth_ << " x " << areaHeight_ << " m" << std::endl;

        if (_sdf->HasElement("obstacle_height_min"))
            obstacleHeightMin_ = _sdf->Get<double>("obstacle_height_min");
        if (_sdf->HasElement("obstacle_height_max"))
            obstacleHeightMax_ = _sdf->Get<double>("obstacle_height_max");
        ignmsg << "  Obstacle height range: [" << obstacleHeightMin_ << ", " << obstacleHeightMax_ << "] m" << std::endl;

        // Calculate bounds (centered at origin)
        xMin_ = -areaWidth_ / 2.0;
        xMax_ = areaWidth_ / 2.0;
        yMin_ = -areaHeight_ / 2.0;
        yMax_ = areaHeight_ / 2.0;

        ignmsg << "  Map bounds: X[" << xMin_ << ", " << xMax_ << "] Y[" << yMin_ << ", " << yMax_ << "]" << std::endl;
        ignmsg << "Configuration complete!" << std::endl;
    }

    /// \brief Called setiap simulation step
    void PostUpdate([[maybe_unused]] const ignition::gazebo::UpdateInfo &_info,
                    const ignition::gazebo::EntityComponentManager &_ecm) override
    {
        if (mapGenerated_)
            return;

        iterationCount_++;
        if (iterationCount_ < 10)
            return;

        ignmsg << "\n=== Starting Map Generation ===" << std::endl;

        // Collect collision data (boxes dan meshes)
        collectCollisionData(_ecm);

        // Generate map
        generateMap();

        mapGenerated_ = true;
        ignmsg << "=== Map Generation Complete ===" << std::endl;
    }

private:
    // Parameters
    std::string outputPath_ = "/tmp";
    std::string mapName_ = "map";
    double resolution_ = 0.05;
    double scanHeight_ = 5.0;
    double areaWidth_ = 20.0;
    double areaHeight_ = 20.0;
    double obstacleHeightMin_ = 0.1;
    double obstacleHeightMax_ = 2.0;
    double xMin_, xMax_, yMin_, yMax_;

    // State
    ignition::gazebo::Entity worldEntity_;
    bool mapGenerated_ = false;
    int iterationCount_ = 0;

    // Collision data
    struct CollisionBox
    {
        ignition::math::AxisAlignedBox box;
        std::string name;
    };
    std::vector<CollisionBox> collisionBoxes_;
    std::vector<MeshData> meshes_;

    // ========================================================================
    // STL MESH LOADING
    // ========================================================================

    /// \brief Load STL file dan return triangles
    bool loadSTL(const std::string &filepath, std::vector<Triangle> &triangles)
    {
        std::ifstream file(filepath, std::ios::binary);
        if (!file.is_open())
        {
            ignerr << "Cannot open STL file: " << filepath << std::endl;
            return false;
        }

        // Check if binary or ASCII STL
        char header[80];
        file.read(header, 80);

        // Read number of triangles (binary STL)
        uint32_t numTriangles = 0;
        file.read(reinterpret_cast<char*>(&numTriangles), sizeof(uint32_t));

        // Verify it's a valid binary STL by checking file size
        file.seekg(0, std::ios::end);
        std::streamsize fileSize = file.tellg();
        std::streamsize expectedSize = 84 + numTriangles * 50;  // header + count + triangles

        if (fileSize == expectedSize)
        {
            // Binary STL
            return loadBinarySTL(filepath, triangles);
        }
        else
        {
            // ASCII STL
            return loadAsciiSTL(filepath, triangles);
        }
    }

    /// \brief Load Binary STL
    bool loadBinarySTL(const std::string &filepath, std::vector<Triangle> &triangles)
    {
        std::ifstream file(filepath, std::ios::binary);
        if (!file.is_open())
            return false;

        // Skip header
        file.seekg(80);

        // Read triangle count
        uint32_t numTriangles;
        file.read(reinterpret_cast<char*>(&numTriangles), sizeof(uint32_t));

        ignmsg << "  Loading binary STL with " << numTriangles << " triangles" << std::endl;

        triangles.reserve(numTriangles);

        for (uint32_t i = 0; i < numTriangles; ++i)
        {
            Triangle tri;
            float data[12];  // normal(3) + v0(3) + v1(3) + v2(3)

            file.read(reinterpret_cast<char*>(data), 12 * sizeof(float));

            tri.normal = ignition::math::Vector3d(data[0], data[1], data[2]);
            tri.v0 = ignition::math::Vector3d(data[3], data[4], data[5]);
            tri.v1 = ignition::math::Vector3d(data[6], data[7], data[8]);
            tri.v2 = ignition::math::Vector3d(data[9], data[10], data[11]);

            // Skip attribute byte count
            uint16_t attr;
            file.read(reinterpret_cast<char*>(&attr), sizeof(uint16_t));

            triangles.push_back(tri);
        }

        return true;
    }

    /// \brief Load ASCII STL
    bool loadAsciiSTL(const std::string &filepath, std::vector<Triangle> &triangles)
    {
        std::ifstream file(filepath);
        if (!file.is_open())
            return false;

        ignmsg << "  Loading ASCII STL..." << std::endl;

        std::string line;
        Triangle currentTri;
        int vertexCount = 0;

        while (std::getline(file, line))
        {
            // Trim whitespace
            size_t start = line.find_first_not_of(" \t");
            if (start == std::string::npos)
                continue;
            line = line.substr(start);

            if (line.find("facet normal") == 0)
            {
                float nx, ny, nz;
                sscanf(line.c_str(), "facet normal %f %f %f", &nx, &ny, &nz);
                currentTri.normal = ignition::math::Vector3d(nx, ny, nz);
                vertexCount = 0;
            }
            else if (line.find("vertex") == 0)
            {
                float x, y, z;
                sscanf(line.c_str(), "vertex %f %f %f", &x, &y, &z);

                if (vertexCount == 0)
                    currentTri.v0 = ignition::math::Vector3d(x, y, z);
                else if (vertexCount == 1)
                    currentTri.v1 = ignition::math::Vector3d(x, y, z);
                else if (vertexCount == 2)
                    currentTri.v2 = ignition::math::Vector3d(x, y, z);

                vertexCount++;
            }
            else if (line.find("endfacet") == 0)
            {
                triangles.push_back(currentTri);
            }
        }

        ignmsg << "  Loaded " << triangles.size() << " triangles from ASCII STL" << std::endl;
        return true;
    }

    /// \brief Load mesh menggunakan Ignition Common MeshManager
    bool loadMeshFromManager(const std::string &uri, const ignition::math::Vector3d &scale,
                             std::vector<Triangle> &triangles)
    {
        auto meshManager = ignition::common::MeshManager::Instance();
        const ignition::common::Mesh *mesh = meshManager->Load(uri);

        if (!mesh)
        {
            ignwarn << "  MeshManager failed to load: " << uri << std::endl;
            return false;
        }

        ignmsg << "  Loaded mesh via MeshManager: " << mesh->SubMeshCount() << " submeshes" << std::endl;

        for (unsigned int s = 0; s < mesh->SubMeshCount(); ++s)
        {
            auto submesh = mesh->SubMeshByIndex(s).lock();
            if (!submesh)
                continue;

            unsigned int indexCount = submesh->IndexCount();
            for (unsigned int i = 0; i < indexCount; i += 3)
            {
                Triangle tri;
                
                auto i0 = submesh->Index(i);
                auto i1 = submesh->Index(i + 1);
                auto i2 = submesh->Index(i + 2);

                tri.v0 = submesh->Vertex(i0);
                tri.v1 = submesh->Vertex(i1);
                tri.v2 = submesh->Vertex(i2);

                // Apply scale
                tri.v0.Set(tri.v0.X() * scale.X(), tri.v0.Y() * scale.Y(), tri.v0.Z() * scale.Z());
                tri.v1.Set(tri.v1.X() * scale.X(), tri.v1.Y() * scale.Y(), tri.v1.Z() * scale.Z());
                tri.v2.Set(tri.v2.X() * scale.X(), tri.v2.Y() * scale.Y(), tri.v2.Z() * scale.Z());

                // Calculate normal
                auto edge1 = tri.v1 - tri.v0;
                auto edge2 = tri.v2 - tri.v0;
                tri.normal = edge1.Cross(edge2).Normalized();

                triangles.push_back(tri);
            }
        }

        ignmsg << "  Total triangles loaded: " << triangles.size() << std::endl;
        return true;
    }

    // ========================================================================
    // RAY-TRIANGLE INTERSECTION (Möller–Trumbore algorithm)
    // ========================================================================

    /// \brief Check ray-triangle intersection
    bool rayTriangleIntersect(const ignition::math::Vector3d &rayOrigin,
                               const ignition::math::Vector3d &rayDir,
                               const Triangle &tri,
                               double &t)
    {
        const double EPSILON = 1e-9;

        ignition::math::Vector3d edge1 = tri.v1 - tri.v0;
        ignition::math::Vector3d edge2 = tri.v2 - tri.v0;

        ignition::math::Vector3d h = rayDir.Cross(edge2);
        double a = edge1.Dot(h);

        if (a > -EPSILON && a < EPSILON)
            return false;  // Ray parallel to triangle

        double f = 1.0 / a;
        ignition::math::Vector3d s = rayOrigin - tri.v0;
        double u = f * s.Dot(h);

        if (u < 0.0 || u > 1.0)
            return false;

        ignition::math::Vector3d q = s.Cross(edge1);
        double v = f * rayDir.Dot(q);

        if (v < 0.0 || u + v > 1.0)
            return false;

        t = f * edge2.Dot(q);

        return t > EPSILON;  // Hit if t > 0
    }

    // ========================================================================
    // COLLISION DATA COLLECTION
    // ========================================================================

    /// \brief Collect semua collision data dari world
    void collectCollisionData(const ignition::gazebo::EntityComponentManager &_ecm)
    {
        ignmsg << "\nCollecting collision data from world..." << std::endl;

        _ecm.Each<ignition::gazebo::components::Collision,
                  ignition::gazebo::components::Name,
                  ignition::gazebo::components::Geometry>(
            [&](const ignition::gazebo::Entity &_entity,
                const ignition::gazebo::components::Collision *,
                const ignition::gazebo::components::Name *_name,
                const ignition::gazebo::components::Geometry *_geom) -> bool
            {
                auto worldPose = ignition::gazebo::worldPose(_entity, _ecm);
                auto geom = _geom->Data();

                ignmsg << "\nProcessing: " << _name->Data() << std::endl;

                if (geom.Type() == sdf::GeometryType::PLANE)
                {
                    ignmsg << "  Skipping ground plane" << std::endl;
                    return true;
                }

                if (geom.Type() == sdf::GeometryType::MESH)
                {
                    // Handle MESH (STL, DAE, OBJ, dll)
                    processMesh(geom, worldPose, _name->Data());
                }
                else
                {
                    // Handle basic shapes
                    processBasicShape(geom, worldPose, _name->Data());
                }

                return true;
            });

        ignmsg << "\n=== Collection Summary ===" << std::endl;
        ignmsg << "  Basic shapes: " << collisionBoxes_.size() << std::endl;
        ignmsg << "  Meshes: " << meshes_.size() << std::endl;

        size_t totalTris = 0;
        for (const auto &m : meshes_)
            totalTris += m.triangles.size();
        ignmsg << "  Total triangles: " << totalTris << std::endl;
    }

    /// \brief Process mesh geometry
    void processMesh(const sdf::Geometry &geom, 
                     const ignition::math::Pose3d &worldPose,
                     const std::string &name)
    {
        auto meshShape = geom.MeshShape();
        if (!meshShape)
        {
            ignwarn << "  Null mesh shape!" << std::endl;
            return;
        }

        std::string uri = meshShape->Uri();
        ignition::math::Vector3d scale = meshShape->Scale();

        ignmsg << "  Mesh URI: " << uri << std::endl;
        ignmsg << "  Scale: " << scale << std::endl;
        ignmsg << "  World Pose: " << worldPose << std::endl;

        // Convert URI ke file path
        std::string filepath = uri;
        if (uri.find("file://") == 0)
        {
            filepath = uri.substr(7);
        }
        else if (uri.find("model://") == 0)
        {
            // Handle model:// URI - need to resolve via GAZEBO_MODEL_PATH
            // For now, try common paths
            std::string modelName = uri.substr(8);
            
            // Try IGN_GAZEBO_RESOURCE_PATH
            const char* resourcePath = std::getenv("IGN_GAZEBO_RESOURCE_PATH");
            if (resourcePath)
            {
                filepath = std::string(resourcePath) + "/" + modelName;
            }
            
            // Try GAZEBO_MODEL_PATH
            if (!std::filesystem::exists(filepath))
            {
                const char* modelPath = std::getenv("GAZEBO_MODEL_PATH");
                if (modelPath)
                {
                    filepath = std::string(modelPath) + "/" + modelName;
                }
            }
        }

        ignmsg << "  Resolved path: " << filepath << std::endl;

        // Load mesh triangles
        MeshData meshData;
        meshData.name = name;

        bool loaded = false;

        // Try loading via MeshManager first
        loaded = loadMeshFromManager(uri, scale, meshData.triangles);

        // If failed, try loading STL directly
        if (!loaded && (filepath.find(".stl") != std::string::npos || 
                        filepath.find(".STL") != std::string::npos))
        {
            loaded = loadSTL(filepath, meshData.triangles);
            
            // Apply scale if loaded directly
            if (loaded)
            {
                for (auto &tri : meshData.triangles)
                {
                    tri.v0.Set(tri.v0.X() * scale.X(), tri.v0.Y() * scale.Y(), tri.v0.Z() * scale.Z());
                    tri.v1.Set(tri.v1.X() * scale.X(), tri.v1.Y() * scale.Y(), tri.v1.Z() * scale.Z());
                    tri.v2.Set(tri.v2.X() * scale.X(), tri.v2.Y() * scale.Y(), tri.v2.Z() * scale.Z());
                }
            }
        }

        if (!loaded || meshData.triangles.empty())
        {
            ignwarn << "  Failed to load mesh, using bounding box fallback" << std::endl;
            
            // Fallback to bounding box
            CollisionBox cb;
            cb.name = name;
            cb.box = ignition::math::AxisAlignedBox(
                worldPose.Pos() + ignition::math::Vector3d(-1, -1, 0) * scale,
                worldPose.Pos() + ignition::math::Vector3d(1, 1, 2) * scale
            );
            collisionBoxes_.push_back(cb);
            return;
        }

        // Transform triangles to world frame
        ignition::math::Vector3d bboxMin(1e9, 1e9, 1e9);
        ignition::math::Vector3d bboxMax(-1e9, -1e9, -1e9);

        for (auto &tri : meshData.triangles)
        {
            // Transform vertices to world frame
            tri.v0 = worldPose.Rot().RotateVector(tri.v0) + worldPose.Pos();
            tri.v1 = worldPose.Rot().RotateVector(tri.v1) + worldPose.Pos();
            tri.v2 = worldPose.Rot().RotateVector(tri.v2) + worldPose.Pos();

            // Transform normal
            tri.normal = worldPose.Rot().RotateVector(tri.normal);

            // Update bounding box
            for (const auto &v : {tri.v0, tri.v1, tri.v2})
            {
                bboxMin.X(std::min(bboxMin.X(), v.X()));
                bboxMin.Y(std::min(bboxMin.Y(), v.Y()));
                bboxMin.Z(std::min(bboxMin.Z(), v.Z()));
                bboxMax.X(std::max(bboxMax.X(), v.X()));
                bboxMax.Y(std::max(bboxMax.Y(), v.Y()));
                bboxMax.Z(std::max(bboxMax.Z(), v.Z()));
            }
        }

        meshData.boundingBox = ignition::math::AxisAlignedBox(bboxMin, bboxMax);

        ignmsg << "  Mesh bounding box: " << bboxMin << " to " << bboxMax << std::endl;
        ignmsg << "  Triangles loaded: " << meshData.triangles.size() << std::endl;

        meshes_.push_back(std::move(meshData));
    }

    /// \brief Process basic shape (box, cylinder, sphere)
    void processBasicShape(const sdf::Geometry &geom,
                           const ignition::math::Pose3d &worldPose,
                           const std::string &name)
    {
        ignition::math::AxisAlignedBox bbox;

        if (geom.Type() == sdf::GeometryType::BOX)
        {
            auto boxSize = geom.BoxShape()->Size();
            bbox = ignition::math::AxisAlignedBox(-boxSize / 2.0, boxSize / 2.0);
            ignmsg << "  Box size: " << boxSize << std::endl;
        }
        else if (geom.Type() == sdf::GeometryType::CYLINDER)
        {
            double r = geom.CylinderShape()->Radius();
            double h = geom.CylinderShape()->Length();
            bbox = ignition::math::AxisAlignedBox(
                ignition::math::Vector3d(-r, -r, -h/2),
                ignition::math::Vector3d(r, r, h/2)
            );
            ignmsg << "  Cylinder r=" << r << " h=" << h << std::endl;
        }
        else if (geom.Type() == sdf::GeometryType::SPHERE)
        {
            double r = geom.SphereShape()->Radius();
            bbox = ignition::math::AxisAlignedBox(
                ignition::math::Vector3d(-r, -r, -r),
                ignition::math::Vector3d(r, r, r)
            );
            ignmsg << "  Sphere r=" << r << std::endl;
        }
        else
        {
            ignwarn << "  Unknown geometry type, skipping" << std::endl;
            return;
        }

        // Transform to world frame
        auto corners = std::vector<ignition::math::Vector3d>{
            bbox.Min(),
            ignition::math::Vector3d(bbox.Max().X(), bbox.Min().Y(), bbox.Min().Z()),
            ignition::math::Vector3d(bbox.Min().X(), bbox.Max().Y(), bbox.Min().Z()),
            ignition::math::Vector3d(bbox.Min().X(), bbox.Min().Y(), bbox.Max().Z()),
            ignition::math::Vector3d(bbox.Max().X(), bbox.Max().Y(), bbox.Min().Z()),
            ignition::math::Vector3d(bbox.Max().X(), bbox.Min().Y(), bbox.Max().Z()),
            ignition::math::Vector3d(bbox.Min().X(), bbox.Max().Y(), bbox.Max().Z()),
            bbox.Max()
        };

        ignition::math::Vector3d worldMin(1e9, 1e9, 1e9);
        ignition::math::Vector3d worldMax(-1e9, -1e9, -1e9);

        for (auto &c : corners)
        {
            auto wc = worldPose.Rot().RotateVector(c) + worldPose.Pos();
            worldMin.X(std::min(worldMin.X(), wc.X()));
            worldMin.Y(std::min(worldMin.Y(), wc.Y()));
            worldMin.Z(std::min(worldMin.Z(), wc.Z()));
            worldMax.X(std::max(worldMax.X(), wc.X()));
            worldMax.Y(std::max(worldMax.Y(), wc.Y()));
            worldMax.Z(std::max(worldMax.Z(), wc.Z()));
        }

        CollisionBox cb;
        cb.name = name;
        cb.box = ignition::math::AxisAlignedBox(worldMin, worldMax);
        collisionBoxes_.push_back(cb);

        ignmsg << "  World bbox: " << worldMin << " to " << worldMax << std::endl;
    }

    // ========================================================================
    // OBSTACLE DETECTION
    // ========================================================================

    /// \brief Check apakah titik (x, y) ada obstacle
    bool isObstacle(double x, double y)
    {
        // Ray dari atas ke bawah
        ignition::math::Vector3d rayOrigin(x, y, scanHeight_);
        ignition::math::Vector3d rayDir(0, 0, -1);

        // Check basic shapes (bounding boxes)
        for (const auto &cb : collisionBoxes_)
        {
            const auto &box = cb.box;

            if (x >= box.Min().X() && x <= box.Max().X() &&
                y >= box.Min().Y() && y <= box.Max().Y())
            {
                double boxZMin = box.Min().Z();
                double boxZMax = box.Max().Z();

                if (boxZMax >= obstacleHeightMin_ && boxZMin <= obstacleHeightMax_)
                {
                    return true;
                }
            }
        }

        // Check meshes dengan ray-triangle intersection
        for (const auto &mesh : meshes_)
        {
            // Quick bounding box check first
            const auto &bbox = mesh.boundingBox;
            if (x < bbox.Min().X() || x > bbox.Max().X() ||
                y < bbox.Min().Y() || y > bbox.Max().Y())
            {
                continue;
            }

            // Check Z range
            if (bbox.Max().Z() < obstacleHeightMin_ || bbox.Min().Z() > obstacleHeightMax_)
            {
                continue;
            }

            // Detailed ray-triangle intersection
            for (const auto &tri : mesh.triangles)
            {
                double t;
                if (rayTriangleIntersect(rayOrigin, rayDir, tri, t))
                {
                    // Calculate hit point Z
                    double hitZ = scanHeight_ - t;

                    // Check if hit is within obstacle height range
                    if (hitZ >= obstacleHeightMin_ && hitZ <= obstacleHeightMax_)
                    {
                        return true;
                    }
                }
            }
        }

        return false;
    }

    // ========================================================================
    // MAP GENERATION
    // ========================================================================

    void generateMap()
    {
        int mapWidth = static_cast<int>(areaWidth_ / resolution_);
        int mapHeight = static_cast<int>(areaHeight_ / resolution_);

        ignmsg << "\nGenerating map: " << mapWidth << " x " << mapHeight << " pixels" << std::endl;

        std::vector<uint8_t> mapData(mapWidth * mapHeight, 254);
        int occupiedCount = 0;
        int progressStep = mapHeight / 10;

        for (int py = 0; py < mapHeight; ++py)
        {
            // Progress indicator
            if (progressStep > 0 && py % progressStep == 0)
            {
                ignmsg << "  Progress: " << (py * 100 / mapHeight) << "%" << std::endl;
            }

            for (int px = 0; px < mapWidth; ++px)
            {
                double wx = xMin_ + (px + 0.5) * resolution_;
                double wy = yMin_ + (py + 0.5) * resolution_;

                int idx = (mapHeight - 1 - py) * mapWidth + px;

                if (isObstacle(wx, wy))
                {
                    mapData[idx] = 0;  // Occupied
                    occupiedCount++;
                }
                else
                {
                    mapData[idx] = 254;  // Free
                }
            }
        }

        ignmsg << "  Progress: 100%" << std::endl;
        ignmsg << "Occupied pixels: " << occupiedCount << " / " << (mapWidth * mapHeight) << std::endl;

        savePgm(mapData, mapWidth, mapHeight);
        saveYaml(mapWidth, mapHeight);
    }

    void savePgm(const std::vector<uint8_t> &data, int width, int height)
    {
        std::filesystem::path outDir(outputPath_);
        if (!std::filesystem::exists(outDir))
            std::filesystem::create_directories(outDir);

        std::string pgmPath = outputPath_ + "/" + mapName_ + ".pgm";
        std::ofstream file(pgmPath, std::ios::binary);
        
        if (!file.is_open())
        {
            ignerr << "Failed to open: " << pgmPath << std::endl;
            return;
        }

        file << "P5\n";
        file << "# Generated by pgm_map_creator_ignition (STL support)\n";
        file << "# Area: " << areaWidth_ << "x" << areaHeight_ << "m\n";
        file << "# Resolution: " << resolution_ << " m/pixel\n";
        file << width << " " << height << "\n";
        file << "255\n";
        file.write(reinterpret_cast<const char*>(data.data()), data.size());
        file.close();

        ignmsg << "Saved: " << pgmPath << std::endl;
    }

    void saveYaml([[maybe_unused]] int width, [[maybe_unused]] int height)
    {
        std::string yamlPath = outputPath_ + "/" + mapName_ + ".yaml";
        std::ofstream file(yamlPath);
        
        if (!file.is_open())
        {
            ignerr << "Failed to open: " << yamlPath << std::endl;
            return;
        }

        file << "# Map generated by pgm_map_creator_ignition (STL support)\n";
        file << "image: " << mapName_ << ".pgm\n";
        file << "resolution: " << resolution_ << "\n";
        file << "origin: [" << xMin_ << ", " << yMin_ << ", 0.0]\n";
        file << "negate: 0\n";
        file << "occupied_thresh: 0.65\n";
        file << "free_thresh: 0.196\n";
        file.close();

        ignmsg << "Saved: " << yamlPath << std::endl;
    }
};

}  // namespace pgm_map_creator

IGNITION_ADD_PLUGIN(
    pgm_map_creator::PgmMapCreatorPlugin,
    ignition::gazebo::System,
    pgm_map_creator::PgmMapCreatorPlugin::ISystemConfigure,
    pgm_map_creator::PgmMapCreatorPlugin::ISystemPostUpdate)

IGNITION_ADD_PLUGIN_ALIAS(
    pgm_map_creator::PgmMapCreatorPlugin,
    "pgm_map_creator::PgmMapCreatorPlugin")
