#!/usr/bin/env python3
"""
Track Generator for F1Tenth Simulation
=======================================
Generates oval_track_simple.world with configurable lane width.

Usage:
    python generate_track.py
    
To change track dimensions, edit the parameters at the top of generate_sdf().
"""

import math

def generate_sdf():
    """Generate SDF world file content."""
    
    # ===== TRACK PARAMETERS (EDIT THESE) =====
    INNER_RADIUS = 1.0      # Inner lane boundary radius (meters)
    LANE_WIDTH = 0.8        # Width of each lane (meters)
    STRAIGHT_LENGTH = 10.0  # Length of straight sections (meters)
    LINE_WIDTH = 0.1        # Width of lane lines (meters)
    # ==========================================
    
    MID_RADIUS = INNER_RADIUS + LANE_WIDTH      # 1.8m
    OUTER_RADIUS = MID_RADIUS + LANE_WIDTH      # 2.6m
    
    # Material colors
    MAT_GREEN = """
          <material>
            <ambient>0 1 0 1</ambient>
            <diffuse>0 1 0 1</diffuse>
            <emissive>0 0.3 0 1</emissive>
          </material>"""
    
    sdf = []
    sdf.append('<?xml version="1.0" ?>')
    sdf.append('<sdf version="1.6">')
    sdf.append('  <world name="oval_track">')
    
    # Basic setup (physics, light, ground)
    sdf.append("""    <physics type="ode">
      <real_time_update_rate>1000.0</real_time_update_rate>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <scene>
      <ambient>0.9 0.9 0.9 1</ambient>
      <background>0.5 0.7 0.9 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 30 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>0 0 -1</direction>
    </light>
    
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></collision>
        <visual name="v">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material>
        </visual>
      </link>
    </model>""")

    # Track Surface (Black asphalt)
    sdf.append(f"""
    <model name="track_surface_main">
      <static>true</static>
      <pose>0 0 0.005 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><box><size>{STRAIGHT_LENGTH} {OUTER_RADIUS*2} 0.01</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <collision name="c">
          <geometry><box><size>{STRAIGHT_LENGTH} {OUTER_RADIUS*2} 0.01</size></box></geometry>
          <surface><friction><ode><mu>100</mu><mu2>100</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>""")
    
    # Left Turn Surface (Cylinder)
    sdf.append(f"""
    <model name="track_surface_left">
      <static>true</static>
      <pose>{-STRAIGHT_LENGTH/2} 0 0.005 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><cylinder><radius>{OUTER_RADIUS}</radius><length>0.01</length></cylinder></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <collision name="c">
          <geometry><cylinder><radius>{OUTER_RADIUS}</radius><length>0.01</length></cylinder></geometry>
          <surface><friction><ode><mu>100</mu><mu2>100</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>""")

    # Right Turn Surface (Cylinder)
    sdf.append(f"""
    <model name="track_surface_right">
      <static>true</static>
      <pose>{STRAIGHT_LENGTH/2} 0 0.005 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><cylinder><radius>{OUTER_RADIUS}</radius><length>0.01</length></cylinder></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <collision name="c">
          <geometry><cylinder><radius>{OUTER_RADIUS}</radius><length>0.01</length></cylinder></geometry>
          <surface><friction><ode><mu>100</mu><mu2>100</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>""")

    # Straight Lines
    def add_straight_line(name, y_pos):
        sdf.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>0 {y_pos} 0.015 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{STRAIGHT_LENGTH} {LINE_WIDTH} 0.001</size></box></geometry>
          {MAT_GREEN}
        </visual>
      </link>
    </model>""")

    add_straight_line("line_top_outer", OUTER_RADIUS)
    add_straight_line("line_bot_outer", -OUTER_RADIUS)
    add_straight_line("line_top_mid", MID_RADIUS)
    add_straight_line("line_bot_mid", -MID_RADIUS)
    add_straight_line("line_top_inner", INNER_RADIUS)
    add_straight_line("line_bot_inner", -INNER_RADIUS)

    # Curved Lines
    def add_curve(name_prefix, center_x, radius, start_angle, end_angle, num_segments=20):
        angle_step = (end_angle - start_angle) / num_segments
        segment_length = 2 * radius * math.sin(abs(angle_step) / 2.0) + 0.02
        
        for i in range(num_segments):
            angle = start_angle + i * angle_step + (angle_step / 2)
            x = center_x + radius * math.cos(angle)
            y = radius * math.sin(angle)
            yaw = angle + (math.pi / 2)
            
            sdf.append(f"""
    <model name="{name_prefix}_{i}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} 0.015 0 0 {yaw:.4f}</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{segment_length:.4f} {LINE_WIDTH} 0.001</size></box></geometry>
          {MAT_GREEN}
        </visual>
      </link>
    </model>""")

    # Left turn curves (x = -5, angles Pi/2 to 3Pi/2)
    add_curve("curve_left_outer", -STRAIGHT_LENGTH/2, OUTER_RADIUS, math.pi/2, 3*math.pi/2, 30)
    add_curve("curve_left_mid", -STRAIGHT_LENGTH/2, MID_RADIUS, math.pi/2, 3*math.pi/2, 25)
    add_curve("curve_left_inner", -STRAIGHT_LENGTH/2, INNER_RADIUS, math.pi/2, 3*math.pi/2, 20)

    # Right turn curves (x = 5, angles -Pi/2 to Pi/2)
    add_curve("curve_right_outer", STRAIGHT_LENGTH/2, OUTER_RADIUS, -math.pi/2, math.pi/2, 30)
    add_curve("curve_right_mid", STRAIGHT_LENGTH/2, MID_RADIUS, -math.pi/2, math.pi/2, 25)
    add_curve("curve_right_inner", STRAIGHT_LENGTH/2, INNER_RADIUS, -math.pi/2, math.pi/2, 20)

    # End (GUI camera, plugins)
    sdf.append("""
    <gui fullscreen='0'>
      <camera name='user_camera'>
        <pose>0 -10 12 0 0.8 1.57</pose>
        <view_controller>orbit</view_controller>
      </camera>
    </gui>
    
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros>
        <namespace>/gazebo</namespace>
        <remapping>model_states:=model_states</remapping>
        <remapping>link_states:=link_states</remapping>
      </ros>
      <update_rate>10.0</update_rate>
    </plugin>
  </world>
</sdf>""")
    
    return '\n'.join(sdf)


if __name__ == "__main__":
    import os
    
    # Generate the world file
    content = generate_sdf()
    
    # Write to oval_track_simple.world in same directory
    script_dir = os.path.dirname(os.path.abspath(__file__))
    output_path = os.path.join(script_dir, "oval_track_simple.world")
    
    with open(output_path, "w") as f:
        f.write(content)
    
    print(f"Generated: {output_path}")
    print("Track parameters:")
    print("  - Inner radius: 1.0m")
    print("  - Lane width: 0.8m")
    print("  - Middle radius: 1.8m")
    print("  - Outer radius: 2.6m")
    print("  - Straight length: 10.0m")
