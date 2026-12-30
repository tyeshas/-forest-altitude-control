from pathlib import Path
import xml.etree.ElementTree as ET


# Use existing PX4 default world
base_world = (
    Path.home()
    / "src/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf"
)

project_dir = Path(__file__).resolve().parent.parent

output_world = project_dir / "worlds/forest.sdf"


# Vegetation colors
colors = {
    "healthy": "0.10 0.65 0.12 1",
    "stressed": "0.90 0.75 0.08 1",
    "dead": "0.48 0.22 0.08 1",
}


def make_tree(name, x, y, height, radius, condition):

    color = colors[condition]

    crown_z = height - radius
    trunk_height = crown_z

    return f"""
    <model name="{name}">

        <static>true</static>

        <pose>{x} {y} 0 0 0 0</pose>

        <link name="tree_link">

            <collision name="trunk_collision">

                <pose>0 0 {trunk_height / 2} 0 0 0</pose>

                <geometry>
                    <cylinder>
                        <radius>0.13</radius>
                        <length>{trunk_height}</length>
                    </cylinder>
                </geometry>

            </collision>

            <visual name="trunk_visual">

                <pose>0 0 {trunk_height / 2} 0 0 0</pose>

                <geometry>
                    <cylinder>
                        <radius>0.13</radius>
                        <length>{trunk_height}</length>
                    </cylinder>
                </geometry>

                <material>
                    <ambient>0.35 0.18 0.07 1</ambient>
                    <diffuse>0.35 0.18 0.07 1</diffuse>
                </material>

            </visual>

            <collision name="canopy_collision">

                <pose>0 0 {crown_z} 0 0 0</pose>

                <geometry>
                    <sphere>
                        <radius>{radius}</radius>
                    </sphere>
                </geometry>

            </collision>

            <visual name="canopy_visual">

                <pose>0 0 {crown_z} 0 0 0</pose>

                <geometry>
                    <sphere>
                        <radius>{radius}</radius>
                    </sphere>
                </geometry>

                <material>
                    <ambient>{color}</ambient>
                    <diffuse>{color}</diffuse>
                </material>

            </visual>

        </link>

    </model>
    """


# Read existing simulation world
tree = ET.parse(base_world)
root = tree.getroot()

world = root.find("world")

if world is None:
    raise RuntimeError("World element not found")

world.set("name", "forest")


# Position, total height, canopy radius, condition
forest_layout = [
    (2.6, 0.0, 3.4, 0.65, "healthy"),
    (-2.6, 0.0, 3.2, 0.60, "stressed"),
    (0.0, 2.6, 3.5, 0.65, "healthy"),
    (0.0, -2.6, 3.6, 0.70, "dead"),

    (2.7, 2.7, 1.5, 0.55, "healthy"),
    (-2.7, 2.7, 1.6, 0.55, "stressed"),
    (2.7, -2.7, 1.5, 0.55, "dead"),
    (-2.7, -2.7, 1.7, 0.60, "healthy"),

    (4.5, 0.0, 2.4, 0.70, "healthy"),
    (-4.5, 0.0, 2.5, 0.70, "dead"),
    (0.0, 4.5, 2.5, 0.70, "healthy"),
    (0.0, -4.5, 2.4, 0.70, "stressed"),

    (4.5, 4.5, 3.3, 0.80, "healthy"),
    (-4.5, 4.5, 3.0, 0.75, "stressed"),
    (4.5, -4.5, 3.2, 0.80, "dead"),
    (-4.5, -4.5, 3.4, 0.80, "healthy"),
]


# Generate forest models
for i, data in enumerate(forest_layout):

    x, y, height, radius, condition = data

    name = f"tree_{i + 1:02d}_{condition}"

    model = make_tree(
        name,
        x,
        y,
        height,
        radius,
        condition
    )

    world.append(ET.fromstring(model))


# Save generated world
output_world.parent.mkdir(
    parents=True,
    exist_ok=True
)

ET.indent(tree, space="    ")

tree.write(
    output_world,
    encoding="utf-8",
    xml_declaration=True
)

print("Forest world successfully generated!")
print(f"File: {output_world}")
print(f"Total trees: {len(forest_layout)}")
