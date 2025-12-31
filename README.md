
# PGM Map Creator Ignition (STL Support)

Ignition Gazebo plugin to automatically generate occupancy grid maps (PGM + YAML) from the world, including STL mesh support.

---

## Features

- Generate `.pgm` and `.yaml` maps directly from Gazebo/Ignition world
- Supports obstacles from:
  - Box, Cylinder, Sphere
  - STL Mesh (binary & ASCII, with ray-triangle intersection)
- Configurable area, resolution, and scan height
- Output ready for ROS2 `nav2_map_server`

---

## Installation

```bash
cd ~/pgm_map_creator_ws
colcon build --packages-select pgm_map_creator_ignition
source install/setup.bash
```

---

## Usage

### 1. Prepare World SDF

Example world with STL:
```xml
<plugin filename="libpgm_map_creator_plugin.so" name="pgm_map_creator::PgmMapCreatorPlugin">
  <output_path>/path/to/output_map</output_path>
  <map_name>stl_map</map_name>
  <resolution>0.05</resolution>
  <scan_height>10.0</scan_height>
  <area_width>30.0</area_width>
  <area_height>30.0</area_height>
  <obstacle_height_min>0.2</obstacle_height_min>   <!-- Ignore floor below 20cm -->
  <obstacle_height_max>3.0</obstacle_height_max>
</plugin>

<model name="stl_map">
  <static>true</static>
  <pose>0 0 0 0 0 0</pose>
  <link name="link">
    <collision name="collision">
      <geometry>
        <mesh>
          <uri>file:///path/to/file/map.stl</uri>
          <scale>1 1 1</scale> <!-- or 0.001 0.001 0.001 if STL is in mm -->
        </mesh>
      </geometry>
    </collision>
    <visual name="visual">
      <geometry>
        <mesh>
          <uri>file:///path/to/file/map.stl</uri>
          <scale>1 1 1</scale>
        </mesh>
      </geometry>
    </visual>
  </link>
</model>
```

### 2. Run Ignition Gazebo

```bash
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=$IGN_GAZEBO_SYSTEM_PLUGIN_PATH:~/pgm_map_creator_ws/install/pgm_map_creator_ignition/lib/pgm_map_creator_ignition
ign gazebo /path/to/world_with_stl.sdf -v 4 -r
```

### 3. Output

The map will be automatically generated at:
```
/path/to/output_map/stl_map.pgm
/path/to/output_map/stl_map.yaml
```

---

## Plugin Parameters

| Parameter              | Description                              | Example        |
|------------------------|------------------------------------------|----------------|
| output_path            | Output map folder                        | /tmp/maps      |
| map_name               | Map file name                            | my_map         |
| resolution             | Resolution (meters/pixel)                | 0.05           |
| scan_height            | Ray casting height                       | 10.0           |
| area_width             | Scan area width (meters)                 | 30.0           |
| area_height            | Scan area height (meters)                | 30.0           |
| obstacle_height_min    | Lower bound for obstacle (meters)        | 0.2            |
| obstacle_height_max    | Upper bound for obstacle (meters)        | 3.0            |

---

## Tips

- If the map is all black, increase `obstacle_height_min` to ignore the floor.
- If your STL is in mm, use `<scale>0.001 0.001 0.001</scale>`.
- Make sure the STL path is correct and accessible.

---

## License

MIT (or as needed)
