/**
 * @file pgm_map_creator_node.cpp
 * @brief ROS 2 Node untuk generate PGM map dari Ignition Gazebo world
 * 
 * Node ini menggunakan ray casting untuk scan world dan menghasilkan
 * occupancy grid map dalam format PGM
 */

#include <rclcpp/rclcpp.hpp>
#include <ignition/gazebo/World.hh>
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/common/Image.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/math/Pose3.hh>

#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <filesystem>

class PgmMapCreator : public rclcpp::Node
{
public:
    PgmMapCreator() : Node("pgm_map_creator")
    {
        // Declare parameters
        this->declare_parameter<std::string>("output_path", "map.pgm");
        this->declare_parameter<std::string>("map_name", "map");
        this->declare_parameter<double>("resolution", 0.05);  // meters per pixel
        this->declare_parameter<double>("map_height", 0.5);   // height untuk ray casting
        this->declare_parameter<double>("x_min", -10.0);
        this->declare_parameter<double>("x_max", 10.0);
        this->declare_parameter<double>("y_min", -10.0);
        this->declare_parameter<double>("y_max", 10.0);
        this->declare_parameter<int>("occupied_threshold", 65);
        this->declare_parameter<int>("free_threshold", 25);

        // Get parameters
        output_path_ = this->get_parameter("output_path").as_string();
        map_name_ = this->get_parameter("map_name").as_string();
        resolution_ = this->get_parameter("resolution").as_double();
        map_height_ = this->get_parameter("map_height").as_double();
        x_min_ = this->get_parameter("x_min").as_double();
        x_max_ = this->get_parameter("x_max").as_double();
        y_min_ = this->get_parameter("y_min").as_double();
        y_max_ = this->get_parameter("y_max").as_double();
        occupied_thresh_ = this->get_parameter("occupied_threshold").as_int();
        free_thresh_ = this->get_parameter("free_threshold").as_int();

        RCLCPP_INFO(this->get_logger(), "PGM Map Creator Node initialized");
        RCLCPP_INFO(this->get_logger(), "Output: %s", output_path_.c_str());
        RCLCPP_INFO(this->get_logger(), "Resolution: %.3f m/pixel", resolution_);
        RCLCPP_INFO(this->get_logger(), "Map bounds: X[%.1f, %.1f] Y[%.1f, %.1f]", 
                    x_min_, x_max_, y_min_, y_max_);

        // Generate map
        generateMap();
    }

private:
    // Parameters
    std::string output_path_;
    std::string map_name_;
    double resolution_;
    double map_height_;
    double x_min_, x_max_, y_min_, y_max_;
    int occupied_thresh_, free_thresh_;

    void generateMap()
    {
        // Calculate map dimensions
        int width = static_cast<int>((x_max_ - x_min_) / resolution_);
        int height = static_cast<int>((y_max_ - y_min_) / resolution_);

        RCLCPP_INFO(this->get_logger(), "Generating map with dimensions: %dx%d pixels", width, height);

        // Initialize map with unknown (gray = 205)
        std::vector<uint8_t> map_data(width * height, 205);

        // Create simple demo map (checkerboard pattern untuk testing)
        // Dalam implementasi real, ini akan diganti dengan ray casting dari Gazebo
        for (int y = 0; y < height; ++y)
        {
            for (int x = 0; x < width; ++x)
            {
                // World coordinates
                double wx = x_min_ + x * resolution_;
                double wy = y_min_ + y * resolution_;

                // Default: free space (white = 254)
                uint8_t pixel_value = 254;

                // Create border walls (occupied = 0)
                if (x < 2 || x >= width - 2 || y < 2 || y >= height - 2)
                {
                    pixel_value = 0;  // Occupied
                }
                // Create some obstacles for demo
                else if (isObstacle(wx, wy))
                {
                    pixel_value = 0;  // Occupied
                }

                // PGM format: row-major, origin at top-left
                // ROS map: origin at bottom-left, so we flip Y
                int idx = (height - 1 - y) * width + x;
                map_data[idx] = pixel_value;
            }
        }

        // Save PGM file
        savePgm(map_data, width, height);

        // Save YAML file for ROS map_server
        saveYaml(width, height);

        RCLCPP_INFO(this->get_logger(), "Map generation complete!");
    }

    bool isObstacle(double x, double y)
    {
        // Demo obstacles - replace dengan actual collision detection
        // Obstacle 1: Box at center
        if (x > -1.0 && x < 1.0 && y > -1.0 && y < 1.0)
            return true;

        // Obstacle 2: Wall segment
        if (x > 3.0 && x < 3.5 && y > -5.0 && y < 5.0)
            return true;

        // Obstacle 3: L-shaped obstacle
        if ((x > -5.0 && x < -3.0 && y > 2.0 && y < 2.5) ||
            (x > -5.0 && x < -4.5 && y > 2.0 && y < 5.0))
            return true;

        return false;
    }

    void savePgm(const std::vector<uint8_t>& data, int width, int height)
    {
        std::string pgm_path = output_path_;
        if (pgm_path.find(".pgm") == std::string::npos)
        {
            pgm_path = output_path_ + "/" + map_name_ + ".pgm";
        }

        // Create directory if needed
        std::filesystem::path dir = std::filesystem::path(pgm_path).parent_path();
        if (!dir.empty() && !std::filesystem::exists(dir))
        {
            std::filesystem::create_directories(dir);
        }

        std::ofstream file(pgm_path, std::ios::binary);
        if (!file.is_open())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open file: %s", pgm_path.c_str());
            return;
        }

        // PGM header (P5 = binary grayscale)
        file << "P5\n";
        file << "# Generated by pgm_map_creator_ignition\n";
        file << width << " " << height << "\n";
        file << "255\n";

        // Write pixel data
        file.write(reinterpret_cast<const char*>(data.data()), data.size());
        file.close();

        RCLCPP_INFO(this->get_logger(), "Saved PGM map: %s", pgm_path.c_str());
    }

    void saveYaml([[maybe_unused]] int width, [[maybe_unused]] int height)
    {
        std::string yaml_path;
        if (output_path_.find(".pgm") != std::string::npos)
        {
            yaml_path = output_path_.substr(0, output_path_.find(".pgm")) + ".yaml";
        }
        else
        {
            yaml_path = output_path_ + "/" + map_name_ + ".yaml";
        }

        std::ofstream file(yaml_path);
        if (!file.is_open())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open file: %s", yaml_path.c_str());
            return;
        }

        // Get just the filename for image path
        std::string pgm_filename = map_name_ + ".pgm";
        if (output_path_.find(".pgm") != std::string::npos)
        {
            pgm_filename = std::filesystem::path(output_path_).filename().string();
        }

        file << "# Map generated by pgm_map_creator_ignition\n";
        file << "image: " << pgm_filename << "\n";
        file << "resolution: " << resolution_ << "\n";
        file << "origin: [" << x_min_ << ", " << y_min_ << ", 0.0]\n";
        file << "negate: 0\n";
        file << "occupied_thresh: " << (occupied_thresh_ / 100.0) << "\n";
        file << "free_thresh: " << (free_thresh_ / 100.0) << "\n";

        file.close();

        RCLCPP_INFO(this->get_logger(), "Saved YAML config: %s", yaml_path.c_str());
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<PgmMapCreator>();
    
    // Node runs once and exits (not spinning)
    // If you want continuous operation, uncomment:
    // rclcpp::spin(node);
    
    rclcpp::shutdown();
    return 0;
}
