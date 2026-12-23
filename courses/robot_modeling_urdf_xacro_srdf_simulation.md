# Course 0: Robot Modeling, URDF, Xacro, SRDF, and Simulation

**Begin by building the robot model.** Tools: CAD, URDF, Xacro, ROS 2, RViz 2, Gazebo Sim, MoveIt 2. Python lab: standard library.

Before solving IK or planning a trajectory, software must know the robot's links, joints, axes, coordinate frames, collision geometry, masses, centers of mass, inertias, tool frames, and controller interfaces. This course starts with a CAD assembly and ends with a robot model that can be visualized, simulated, and configured for planning.

## Learning outcomes
1. Decompose a CAD assembly into rigid links and joints.
2. Define joint origins, axes, limits, and parent-child relationships.
3. Write URDF visual, collision, and inertial elements.
4. Use Xacro properties, macros, arguments, and includes.
5. Define SRDF groups, end effectors, virtual joints, and disabled collision pairs.
6. Publish TF with robot_state_publisher and inspect the model in RViz 2.
7. Distinguish visualization from physics simulation in Gazebo.
8. Configure simulation-only ros2_control.
9. Connect the robot description to MoveIt 2.
10. Validate the model before kinematics and planning.

## 1. CAD-to-simulation workflow
1. Design the assembly in CAD.
2. Split it into rigid bodies that become URDF links.
3. Identify each mechanical joint center and axis.
4. Export visual meshes and simplified collision meshes.
5. Obtain mass, center-of-mass, and inertia data from CAD or measurement.
6. Create the URDF/Xacro kinematic tree.
7. Expand Xacro and validate the URDF.
8. Publish the model and joint states; inspect TF and geometry in RViz.
9. Add physics and simulated controllers for Gazebo.
10. Create the SRDF and MoveIt 2 configuration.
11. Verify all applications use consistent robot descriptions and joint names.

A model that looks correct in RViz is not necessarily a physically correct dynamic model.

## 2. Links, joints, and coordinate frames

A **link** is a rigid body: base, upper arm, forearm, wrist, flange, or tool mount. A **joint** connects a parent link to a child link and defines permitted relative motion.

| Joint type | DOF | Typical use |
|---|---:|---|
| fixed | 0 | Rigid sensor or tool mount |
| revolute | 1 | Rotary joint with bounded angle |
| continuous | 1 | Rotary joint without position wrap limit |
| prismatic | 1 | Linear slide |
| planar | 3 | Planar translation and rotation |
| floating | 6 | Free 3D root motion |

A serial manipulator is a tree. Each child link has one parent joint. Dual-arm robots may have two branches sharing a base.

The joint origin defines the parent-to-joint transform. XYZ is in metres; RPY is in radians. The axis is expressed in the joint frame and defines the motion direction:

\[
R(\theta)=\exp([\hat a]_\times\theta)
\]

~~~xml
<joint name="shoulder_joint" type="revolute">
  <parent link="base_link"/>
  <child link="upper_arm_link"/>
  <origin xyz="0 0 0.18" rpy="0 0 0"/>
  <axis xyz="0 1 0"/>
  <limit lower="-2.6" upper="2.6"
         effort="80" velocity="1.5"/>
</joint>
~~~

Values are illustrative. Use verified robot specifications.

## 3. URDF: robot structure

URDF describes links, joints, geometry, and physical properties. A link can contain visual, collision, and inertial elements.

~~~xml
<link name="upper_arm_link">
  <visual>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <geometry>
      <mesh filename="package://my_robot_description/meshes/upper_arm_visual.stl"
            scale="0.001 0.001 0.001"/>
    </geometry>
  </visual>
  <collision>
    <geometry>
      <mesh filename="package://my_robot_description/meshes/upper_arm_collision.stl"
            scale="0.001 0.001 0.001"/>
    </geometry>
  </collision>
  <inertial>
    <origin xyz="0 0 0.08" rpy="0 0 0"/>
    <mass value="2.4"/>
    <inertia ixx="0.012" ixy="0" ixz="0"
             iyy="0.010" iyz="0" izz="0.004"/>
  </inertial>
</link>
~~~

These numbers are examples, not validated physical data.

## 4. Visual, collision, and inertial geometry

**Visual geometry** is optimized for appearance and may use detailed meshes.

**Collision geometry** is used by MoveIt and physics engines. It should usually be simpler than visual geometry while preserving safety-relevant occupied volume. Boxes, cylinders, spheres, capsules, and simplified meshes are common.

**Inertial geometry** defines mass, center-of-mass frame, and inertia tensor:

\[
I=
\begin{bmatrix}
I_{xx}&I_{xy}&I_{xz}\\
I_{xy}&I_{yy}&I_{yz}\\
I_{xz}&I_{yz}&I_{zz}
\end{bmatrix}
\]

The inertial origin is not necessarily the visual mesh origin or link origin. The tensor must be expressed in the inertial frame. Incorrect mass, COM, or inertia can make simulation unrealistic even when the robot looks correct.

## 5. CAD export and mesh preparation
- Separate rigid bodies and identify joint centers/axes.
- Choose consistent link coordinate frames.
- Remove tiny details that do not affect appearance or collision.
- Export visual and collision meshes in documented units.
- Record mass, COM, inertia, joint limits, and TCP transform.
- Confirm whether CAD exported millimetres or metres.
- Confirm mesh orientation, origin, and package path.
- Compare link transforms against CAD at zero and known test poses.

A millimetre mesh interpreted as metres is 1000 times too large. Never guess mesh scale.

## 6. Xacro: reusable URDF generation

Xacro is an XML macro language that generates URDF. Use properties for shared dimensions, macros for repeated structures, arguments for variants, and includes for reusable components.

~~~xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="teaching_arm">
  <xacro:property name="upper_arm_length" value="0.32"/>
  <xacro:macro name="simple_link" params="name length mass">
    <link name="\${name}">
      <visual><geometry><box size="0.06 0.06 \${length}"/></geometry></visual>
      <collision><geometry><box size="0.06 0.06 \${length}"/></geometry></collision>
      <inertial>
        <origin xyz="0 0 \${length/2}" rpy="0 0 0"/>
        <mass value="\${mass}"/>
        <inertia ixx="0.01" ixy="0" ixz="0"
                 iyy="0.01" iyz="0" izz="0.002"/>
      </inertial>
    </link>
  </xacro:macro>
  <link name="base_link"/>
  <xacro:simple_link name="upper_arm_link"
                     length="\${upper_arm_length}" mass="2.0"/>
  <joint name="shoulder_joint" type="revolute">
    <parent link="base_link"/><child link="upper_arm_link"/>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.5" upper="2.5" effort="60" velocity="1.2"/>
  </joint>
</robot>
~~~

In production, inertial properties must be physically valid for each link; do not copy arbitrary inertia values from this macro example.

Expand Xacro before validating:

~~~bash
ros2 run xacro xacro robot.urdf.xacro > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
~~~

Inspect the expanded URDF when debugging nested macros.

## 7. SRDF: semantic robot description

URDF describes physical and kinematic structure. SRDF adds MoveIt semantics: planning groups, joint/link collections, end effectors, virtual joints, named states, and disabled self-collision pairs.

~~~xml
<robot name="teaching_arm">
  <group name="arm">
    <chain base_link="base_link" tip_link="tool0"/>
  </group>
  <group name="gripper">
    <joint name="gripper_finger_joint"/>
  </group>
  <end_effector name="paint_tool" parent_link="tool0" group="gripper"/>
  <virtual_joint name="world_joint" type="fixed"
                 parent_frame="world" child_link="base_link"/>
  <disable_collisions link1="base_link"
                      link2="upper_arm_link" reason="Adjacent"/>
</robot>
~~~

Names must exist in the URDF. A virtual joint defines the robot-root relation to the planning world; it does not prove physical mounting. Disabled collision pairs must be reviewed, not added simply to make planning succeed.

| File | Responsibility |
|---|---|
| URDF | Which links and joints physically/kinematically exist? |
| Xacro | How are reusable, parameterized URDF variants generated? |
| SRDF | Which joints form planning groups and which links define end effectors? |

## 8. TF, robot_state_publisher, and RViz 2

robot_state_publisher reads the robot description and joint states, computes link transforms, and publishes TF. joint_state_publisher can publish sample positions when no real or simulated controller is connected.

RViz 2 displays RobotModel, TF frames, joint states, planning scenes, trajectories, and sensors. A successful RViz display proves the model loads; it does not validate inertia, collision accuracy, limits, controller behavior, or physical dynamics.

~~~bash
ros2 topic list
ros2 topic echo /joint_states
ros2 run tf2_tools view_frames
~~~

## 9. Gazebo and physics simulation

Gazebo adds physics, contacts, gravity, sensors, and a simulated environment. A simulation model needs valid inertial properties, collision geometry, physics settings, simulated sensors, a simulation control plugin, ros2_control configuration, and controller YAML.

Modern Gazebo Sim commonly integrates through gz_ros2_control. Gazebo Classic uses a different integration path. Plugin names and interfaces depend on installed ROS 2 and Gazebo versions; do not mix generations.

Conceptual simulation-only block:

~~~xml
<ros2_control name="SimulatedArm" type="system">
  <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
  <joint name="shoulder_joint">
    <command_interface name="position"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
~~~

The exact plugin, interfaces, and YAML must match installed versions. A simulated position interface is not a validated physical torque interface.

## 10. MoveIt 2 configuration

MoveIt 2 consumes URDF and SRDF plus configuration for kinematics solvers, joint limits, planning pipelines, planners, controllers, planning-scene monitoring, and trajectory execution.

Check:
1. Planning groups contain intended joints.
2. Group base and tip links are correct.
3. End-effector link matches the tool/TCP convention.
4. Joint names and order match the controller.
5. Self-collision matrix has been reviewed.
6. RViz, Gazebo, MoveIt, and controller use consistent descriptions.
7. Planning frame and virtual joint are correct.

## 11. ROS 2 package layout

~~~text
my_robot_description/
├── package.xml
├── CMakeLists.txt
├── launch/
│   ├── display.launch.py
│   └── gazebo.launch.py
├── urdf/
│   ├── robot.urdf.xacro
│   ├── materials.xacro
│   └── ros2_control.xacro
├── meshes/
│   ├── visual/
│   └── collision/
├── config/controllers.yaml
└── rviz/robot.rviz

my_robot_moveit_config/
├── config/
│   ├── robot.srdf
│   ├── kinematics.yaml
│   ├── joint_limits.yaml
│   └── moveit_controllers.yaml
└── launch/
~~~

Keep description and MoveIt configuration packages separate so one model can be reused in visualization, simulation, and planning.

## 12. Validation checklist

**URDF/Xacro**
- [ ] Unique link and joint names.
- [ ] All parent and child references exist.
- [ ] Kinematic structure is a valid tree.
- [ ] Joint origins and axes match CAD.
- [ ] Limits and units are correct.
- [ ] Mesh paths and scales are correct.
- [ ] Collision geometry is conservative and practical.
- [ ] Inertial origins, masses, and tensors are plausible.

**SRDF/MoveIt**
- [ ] Group names and references exist.
- [ ] End-effector parent link and group are correct.
- [ ] Virtual joint and planning frame are correct.
- [ ] Disabled collision pairs have justified reasons.
- [ ] Kinematics and controller configurations use matching joint names.

**Simulation**
- [ ] TF has the expected root and transforms.
- [ ] Joint states update with expected names and units.
- [ ] Gazebo uses the intended plugin.
- [ ] Controllers expose expected interfaces.
- [ ] Simulation and MoveIt load the same robot description.
- [ ] Simulation and physical hardware interfaces are not confused.

## 13. Python validation lab

The standard-library lab checks duplicate names, missing link references, tree connectivity, joint axes and limits, inertial values, and SRDF references.

~~~bash
python python_exercises/course_00_robot_description.py
python -m unittest discover -s python_exercises -p "test_course_00*.py" -v
~~~

This is a first-pass teaching validator, not a replacement for Xacro expansion, check_urdf, MoveIt Setup Assistant, Gazebo testing, or engineering review.

## 14. Exercises

1. Explain link versus joint.
2. Why does a revolute joint need an axis?
3. Distinguish joint origin and visual origin.
4. Why is collision geometry often simpler than visual geometry?
5. What belongs in the inertial element?
6. Why is inertial origin separate from mesh origin?
7. What problem does Xacro solve?
8. Distinguish URDF and SRDF.
9. What is a MoveIt planning group?
10. What does a fixed virtual joint represent?
11. Why is RViz insufficient to validate dynamics?
12. What does Gazebo need beyond visual geometry?
13. Why must ros2_control names match the robot model?
14. Why can detailed collision meshes slow planning?
15. How would you verify a joint axis against CAD?

**Answer guide:** A link is a rigid body; a joint defines relative motion. The axis defines motion direction. Joint origin defines parent-to-joint transform; visual origin positions geometry inside a link. Collision geometry is simplified for efficient conservative checking. Inertial data includes mass, COM, and tensor in its own frame. Xacro generates reusable URDF; SRDF adds planning semantics. A planning group selects joints. A virtual joint relates root to planning world. RViz does not validate physical properties. Gazebo additionally needs physics, collision, sensors, and simulation control. Name mismatches break state/command mapping. Detailed meshes increase collision cost. Compare axis and origin to CAD datums and verify the child-link motion after a known small joint rotation.

## 15. Capstone: create a simulated 7-DOF painting robot

Create a ROS 2 description package with base, shoulder, upper arm, elbow, forearm, wrist, flange, and paint-tool links; seven verified revolute joints; visual and simplified collision meshes; CAD-derived inertias; limits; tool0 and TCP frames; Xacro macros; SRDF arm group and paint-tool end-effector; RViz visualization; Gazebo simulation with simulation-only ros2_control; and MoveIt 2 configuration.

Submit CAD-to-URDF frame mapping, source files, validation logs, RViz/Gazebo screenshots, joint-limit table, and test report. Demonstrate consistent transforms in visualization and planning.

**No physical hardware execution is part of this course.** Real deployment requires verified geometry, calibrated frames, validated dynamics, approved interfaces, and safety commissioning.
