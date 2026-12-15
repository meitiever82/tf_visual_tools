# TF Visual Tools

Easily move `\tf` frames in rviz2 around using your keyboard or mouse. Use as a simple calibration-by-eye tool or add menus and interative markers to create customized functionality.

![](resources/demo.png)
Screenshot of the TF Visual Tools GUI.


This open source project was ported by [Gokhul Raj Ravikumar](https://github.com/Gokhulraj6200) at [Fraunhofer IIS/EAS](https://www.eas.iis.fraunhofer.de/).
Porting was done from ROS 1 Kinetic to ROS 2 Humble. The original kinetic version can be found [here](https://github.com/PickNikRobotics/tf_visual_tools). 

## Install

### Build from Source

To build this package, ``git clone`` this repo into a [ros2 workspace](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html) and be sure to install necessary dependencies by running the following command in the root of your colcon workspace:

    rosdep install -y --from-paths src --ignore-src --rosdistro humble
## Usage of TF Visual Tools:

* Start Rviz and add the TF Visual Tools GUI to Rviz: `Panels > Add New Panel`
* Then select the TF Visual Tools GUI: `tf_visual_tools/TFVisualTools`
* Start the TF publisher: `ros2 run tf_visual_tools tf_publisher_node`

These steps are already completed when running `ros2 launch tf_visual_tools tf_publisher.launch.py`

### Creating and Removing TFs
![](resources/create_tab.png)

#### To create a TF:
1. select a TF from the `from:` dropdown list or type a new name.
2. enter a name for the TF in the `to:` line.
3. check whether you would like the TF to have an [interactive marker](http://wiki.ros.org/rviz/Tutorials/Interactive%20Markers%3A%20Getting%20Started) associated with it.
4. check whether you would like to attach menu options to your interactive markers. If you do want menus, you will be prompted to select a text file that contains the menu titles.
5. click `Create TF`.

**Note:** see the `File Formats` section for details about file format.

**Note:** see the `Interactive Markers and Menu Selections` for details about using the menu items.

#### To remove a TF:
1. select the TF from the dropdown list.
2. click `Remove TF`

### Interactive Markers and Menu Selections

Due to limitations in the Interactive Markers package, all interactive markers will have menus if enabled and all menus will have the same choices.

For each menu item, a publisher will be created with the topic name:

For example: 

* Items without sub menus: `/imarker/menu_item_B`
* Items with sub menus: `/imarker/menu_item_A_sub_entry_1`

When the menu items are selected, a value of `true` will be published to the corresponding topic. Create a subscriber in your own code to handle menu selections.

### Manipulating TFs
![](resources/manipulation_tab.png)

The TFs you create can be manipulated through the GUI or the keyboard.

#### Manipulation with the GUI:
1. select the TF that you would like to manipulate from the dropdown list.
2. set the individual degree of freedom values or use the `+` and `-` buttons to increment the desired degree of freedom. The incrementation is determined by values set in `Delta xyz` and `Delta rpy`.

#### Manipulation with the Keyboard:
1. Select the TF that you would like to manipulate from the dropdown list.
2. Use the following commands to manipuate the TF:

```
Move: X Y Z R P Yaw
-------------------
+     q w e r t y
-     a s d f g h
fast  u
med   i
slow  o
```

**Note:** The `Manipulate` tab must have focus. If the keyboard commands are not working, try clicking the tab again as it probably lost focus.

#### Manipulation with the Interactive Markers:
1. Interactive Marker positions are changed by dragging either the grey box or grabbing one of the arrows or rings to change position or rotation of a single degree of freedom.

## Calibrating an existing TF tree (proxy mode)

Normal mode above publishes the TFs you create on `/tf`. It never touches another
node's output, so an existing tree cannot be adjusted that way: the original
publisher keeps writing the same frames and TF2 keeps whichever value arrives
first. Proxy mode is the mode to use when a tree is already being published and
you want to fine-tune some of its edges.

The proxy owns `/tf` and `/tf_static`. The original publishers write
`/tf_original` and `/tf_static_original` instead. The proxy caches the whole
tree, forwards every untouched edge, and replaces only the edges you enabled.

```text
original dynamic publisher -> /tf_original        --+
                                                    +-> proxy -> /tf, /tf_static
original static publisher  -> /tf_static_original --+
```

### Start it

Two terminals. The first one starts the proxy and RViz:

```bash
ros2 launch tf_visual_tools tf_publisher_takeover.launch.py
```

It prints the second command for you. For the demo static tree:

```bash
ros2 launch tf_visual_tools airy_tf_tree.launch.py \
  tf_static_topic:=/tf_static_original use_sim_time:=false
```

Or the demo dynamic tree (choose one, not both):

```bash
ros2 launch tf_visual_tools airy_dynamic_tree.launch.py \
  tf_topic:=/tf_original use_sim_time:=false
```

**The topic override is required.** Both tree launch files default to the real
`/tf` and `/tf_static`; without the override they collide with the proxy, so
`/tf_static` has two publishers and the proxy receives nothing. To have the
first command start the static tree itself, pass
`tf_source_launch:=airy_tf_tree.launch.py`.

If another stack on the same ROS domain publishes the same frames, put this
whole session on a private domain so nothing else can win the frame:

```bash
ros2 launch tf_visual_tools tf_publisher_takeover.launch.py domain_id:=42
```

Every other terminal then needs `export ROS_DOMAIN_ID=42` before the second
command or any `ros2 topic` call. The printed source command already includes
this prefix.

### Adjust an edge

1. Open the **Manipulate** tab.
2. Enter the edge's **direct** parent in `from:` and its child in `to:`, then
   import it. Only direct edges can be adjusted: `base_link` to `rslidar` is a
   composed transform (`base_link -> imu_link -> rslidar`), so the panel rejects
   it with *This is a composed transform*. Adjust `imu_link -> rslidar`, or
   `base_link -> imu_link`, instead.
3. Change the six values, or drag the interactive marker. Translation is in
   metres, `roll pitch yaw` in degrees. Small increments work best, for example
   `Delta xyz` `0.005` and `Delta rpy` `0.1`.
4. The edge is published on the topic matching its original type: a static edge
   goes to `/tf_static` on change, a dynamic edge to `/tf` at 50 Hz.
5. Disabling the override restores the cached original value.

The **Enable publishing** button in normal mode is not what takes a tree over;
takeover is the `manage_existing_tf` proxy, which the launch file above sets up.

Verify the effective value from a shell:

```bash
ros2 run tf2_ros tf2_echo imu_link rslidar
ros2 topic info /tf_static        # publisher count must be 1
```

### Save and load

The **Save / Load** tab writes a snapshot of the whole discovered tree, not just
the edges you changed. Each entry stores the parent, child, dynamic/static type,
original value, effective value and the modified flag. Loading a file re-enables
its modified edges after you confirm. Nothing is written back to a vehicle
calibration YAML automatically.

### Limits

The proxy can only redirect publishers it started. A publisher launched
elsewhere, such as one started by a vehicle bring-up launch, still writes the
real topics and wins the frame. Three seconds after startup the proxy logs
`Other nodes also advertise ...` when it sees such a publisher. That warning is
harmless if the other node publishes nothing; check with `ros2 topic echo`
before assuming it is the cause of a problem. For real vehicle takeover use
`scripts/isolate_static_tf_publisher.sh`, which stops, verifies and restores the
original process. See `TF_PROXY_DESIGN.md` for the full contract and the
operator rules.

### Saving and Loading TFs
![](resources/save_tab.png)

These buttons will either save or load a group of TFs.

## File Formats

There are two types of files used in the `tf_visual_tools` package:

* saved TFs
* interactive marker menus

### Saved TF file format:

```
#ID FRAME_ID CHILD_FRAME_ID X Y Z ROLL PITCH YAW
# (comment line)
# space delimeter
0 map tf1 1 -0.38627 -0.277768 0.489805 0 -0 0
1 tf1 tf3 1 0.267982 -0.515831 0.31561 0 -0 0
... and so on ...
```

`ID` - an integer id for the frame.

`From` and `To` - strings with the corresponding TF names.

`IMarker` and `Menus` - bool (0 or 1) indicating whether the TF has an interactive marker and menus.

`X`, `Y`, `Z`, `ROLL`, `PITCH`, `YAW` - doubles corresponding to the TFs degrees of freedom.

### Interactive Marker Menus

```
# example menu file
# (shebang anywhere in line comments line)
# FORMAT: (supports only 1 sub level, sub menus cannot have sub menus) 
# (num sub menus), menu title 
# submenu title
# very little error checking done... so check your input.
3, menu item A
sub entry 1
sub entry 2
sub entry 3
0, menu item B
0, menu item C
2, menu item D
sub entry 1
sub entry 2
```
