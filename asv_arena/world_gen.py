"""Membuat worlds/asv_arena.sdf (Gazebo gz-sim Fortress/Garden/Harmonic)."""
import math, os, sys
from . import track as T

def box(name, pose, size, rgb, collide=True, alpha=1.0, emissive=None):
    r, g, b = rgb
    em = f"<emissive>{emissive[0]} {emissive[1]} {emissive[2]} 1</emissive>" if emissive else ""
    col = (f"<collision name='c'><geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry></collision>"
           if collide else "")
    return f"""
    <model name='{name}'><static>true</static><pose>{pose[0]} {pose[1]} {pose[2]} 0 0 0</pose>
      <link name='l'>{col}
        <visual name='v'><geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>
          <transparency>{round(1-alpha,3)}</transparency>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>{em}</material></visual>
      </link></model>"""

def ball(name, xy, rgb, r=0.15):
    return f"""
    <model name='{name}'><static>true</static><pose>{xy[0]} {xy[1]} 0.0 0 0 0</pose>
      <link name='l'>
        <collision name='c'><geometry><sphere><radius>{r}</radius></sphere></geometry></collision>
        <visual name='v'><geometry><sphere><radius>{r}</radius></sphere></geometry>
          <material><ambient>{rgb[0]} {rgb[1]} {rgb[2]} 1</ambient><diffuse>{rgb[0]} {rgb[1]} {rgb[2]} 1</diffuse>
          <emissive>{rgb[0]*0.5} {rgb[1]*0.5} {rgb[2]*0.5} 1</emissive></material></visual>
      </link></model>"""

RED, GREEN, BLUE = (1.0, 0.1, 0.1), (0.1, 0.85, 0.2), (0.05, 0.25, 1.0)

def lane(prefix, mirror):
    m = -1.0 if mirror else 1.0
    f = lambda p: (m * p[0], p[1])
    s = ""
    for i, p in enumerate(T.GREEN_BUOYS): s += ball(f"{prefix}green_{i+1}", f(p), GREEN)
    for i, p in enumerate(T.RED_BUOYS):   s += ball(f"{prefix}red_{i+1}", f(p), RED)
    for i, p in enumerate(T.DOCK_BALLS):  s += ball(f"{prefix}dock_ball_{i+1}", f(p), BLUE)
    s += box(f"{prefix}dock", (*f(T.DOCK_BOX), 0.1), (*T.DOCK_SIZE, 0.3), (0.95, 0.95, 0.95))
    s += box(f"{prefix}surface_box", (*f(T.SURFACE_BOX), 0.02), (*T.BOX_SIZE, 0.02), GREEN, False, emissive=(0.1, 0.5, 0.1))
    s += box(f"{prefix}underwater_box", (*f(T.UNDERWATER_BOX), -0.40), (*T.BOX_SIZE, 0.02), BLUE, False, emissive=(0.0, 0.1, 0.6))
    return s

def boat(right=False):
    x, y = T.START
    yaw = T.START_YAW
    if right:
        x, yaw = -x, math.pi - yaw
    return f"""
    <model name='asv'><pose>{x} {y} 0.0 0 0 {yaw}</pose>
      <link name='base_link'><gravity>false</gravity>
        <inertial><mass>7.5</mass><inertia><ixx>0.2</ixx><iyy>0.4</iyy><izz>0.5</izz></inertia></inertial>
        <collision name='hull_c'><geometry><box><size>0.9 0.5 0.2</size></box></geometry></collision>
        <visual name='hull_v'><geometry><box><size>0.9 0.5 0.2</size></box></geometry>
          <material><ambient>1 0.5 0 1</ambient><diffuse>1 0.5 0 1</diffuse></material></visual>
        <visual name='mast'><pose>-0.2 0 0.2 0 0 0</pose><geometry><box><size>0.1 0.1 0.3</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
        <sensor name='surface_cam' type='camera'><pose>0.40 0 0.25 0 0.35 0</pose>
          <always_on>1</always_on><update_rate>15</update_rate><topic>camera/surface/image</topic>
          <camera><horizontal_fov>1.4</horizontal_fov><image><width>640</width><height>480</height></image>
            <clip><near>0.1</near><far>60</far></clip></camera></sensor>
        <sensor name='underwater_cam' type='camera'><pose>0.0 0 -0.11 0 1.5708 0</pose>
          <always_on>1</always_on><update_rate>15</update_rate><topic>camera/underwater/image</topic>
          <camera><horizontal_fov>1.6</horizontal_fov><image><width>640</width><height>480</height></image>
            <clip><near>0.05</near><far>10</far></clip></camera></sensor>
      </link>
      <plugin filename='gz-sim-velocity-control-system' name='gz::sim::systems::VelocityControl'/>
      <plugin filename='gz-sim-odometry-publisher-system' name='gz::sim::systems::OdometryPublisher'>
        <odom_frame>world</odom_frame><robot_base_frame>asv</robot_base_frame>
        <dimensions>3</dimensions><odom_publish_frequency>30</odom_publish_frequency></plugin>
    </model>"""

def build(right=False):
    W, H = 60.0, 30.0
    s = """<?xml version='1.0'?>
<sdf version='1.8'>
<world name='asv_arena'>
  <physics name='p' type='dart'><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
  <plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
  <plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
  <plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'><render_engine>ogre2</render_engine></plugin>

  <!-- TERANG: ambient tinggi, tanpa bayangan gelap, langit biru muda -->
  <scene><ambient>0.85 0.85 0.85 1</ambient><background>0.62 0.84 0.98 1</background><shadows>false</shadows></scene>
  <light type='directional' name='sun'><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
    <diffuse>1 1 1 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>-0.3 0.2 -1</direction></light>
  <light type='directional' name='fill'><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
    <diffuse>0.6 0.6 0.6 1</diffuse><specular>0 0 0 1</specular><direction>0.4 -0.3 -1</direction></light>
"""
    s += box("ground", (0, 0, -1.6), (120, 80, 0.1), (0.93, 0.9, 0.78))
    s += box("pool_floor", (0, 0, -1.2), (W, H, 0.1), (0.85, 0.95, 1.0))
    s += box("water", (0, 0, 0), (W, H, 0.01), (0.45, 0.8, 0.95), collide=False, alpha=0.45)
    wall = (0.98, 0.98, 0.98)
    s += box("wall_n", (0, H/2, -0.3), (W, 0.3, 1.8), wall)
    s += box("wall_s", (0, -H/2, -0.3), (W, 0.3, 1.8), wall)
    s += box("wall_w", (-W/2, 0, -0.3), (0.3, H, 1.8), wall)
    s += box("wall_e", (W/2, 0, -0.3), (0.3, H, 1.8), wall)
    s += box("wall_mid", (0, 0, -0.3), (0.2, H, 1.8), wall)
    s += lane("L_", False) + lane("R_", True) + boat(right)
    s += "\n</world>\n</sdf>\n"
    return s

def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "worlds/asv_arena.sdf"
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    open(out, "w").write(build(False))
    right = out.replace(".sdf", "_right.sdf")
    open(right, "w").write(build(True))
    print("ditulis:", out, "dan", right)

if __name__ == "__main__":
    main()
