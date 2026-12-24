"""Build the realistic furnished-office Gazebo SDF world."""
import math
import xml.etree.ElementTree as E
from pathlib import Path

from make_assets import ASSETS, ensure_assets
from scene import CAM_HFOV, CAM_PITCH, CAM_X, CAM_Z, FURNITURE, TARGETS


def add(parent, tag, value=None, **attrs):
    node = E.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def apply_material(visual, color=None, tex=None, roughness=0.7, metalness=0.0,
                   emissive=None, specular="0.18 0.18 0.18 1"):
    mat = add(visual, "material")
    if tex is not None:
        add(mat, "ambient", "0.42 0.42 0.42 1")
        add(mat, "diffuse", "0.92 0.92 0.92 1")
        add(mat, "specular", specular)
        if emissive:
            add(mat, "emissive", emissive)
        pbr = add(mat, "pbr")
        metal = add(pbr, "metal")
        add(metal, "albedo_map", (ASSETS / tex).as_uri())
        add(metal, "roughness", roughness)
        add(metal, "metalness", metalness)
    else:
        add(mat, "ambient", color)
        add(mat, "diffuse", color)
        add(mat, "specular", specular)
        if emissive:
            add(mat, "emissive", emissive)


def shape(link, name, kind, dims, pose, color="0.8 0.8 0.8 1",
          collision=True, tex=None, roughness=0.7, metalness=0.0,
          emissive=None, specular="0.18 0.18 0.18 1"):
    for tag in (("visual", "collision") if collision else ("visual",)):
        part = add(link, tag, name=name + "_" + tag)
        add(part, "pose", pose)
        geom = add(add(part, "geometry"), kind)
        for key, value in dims.items():
            add(geom, key, value)
        if tag == "visual":
            apply_material(
                part, color=color, tex=tex, roughness=roughness,
                metalness=metalness, emissive=emissive, specular=specular,
            )


def mesh_shape(link, name, obj_name, pose, color="0.8 0.8 0.8 1",
               tex=None, roughness=0.65, metalness=0.0, emissive=None,
               scale="1 1 1"):
    part = add(link, "visual", name=name + "_visual")
    add(part, "pose", pose)
    geom = add(add(part, "geometry"), "mesh")
    add(geom, "uri", (ASSETS / obj_name).as_uri())
    if scale != "1 1 1":
        add(geom, "scale", scale)
    apply_material(part, color=color, tex=tex, roughness=roughness,
                   metalness=metalness, emissive=emissive)


def inertia(link, mass, xyz, pose=None):
    i = add(link, "inertial")
    if pose:
        add(i, "pose", pose)
    add(i, "mass", mass)
    tensor = add(i, "inertia")
    for key, val in zip(("ixx", "iyy", "izz"), xyz):
        add(tensor, key, val)
    for key in ("ixy", "ixz", "iyz"):
        add(tensor, key, 0)


def build_office_chair(link, prefix="ch", seat_tex="fabric_chair.png", yaw_pose="0 0 0 0 0 0"):
    # Contoured ergonomic office chair facing +X in local coords (seat at 0.46 m).
    # 5-star caster base
    shape(link, f"{prefix}_hub", "cylinder", {"radius": "0.045", "length": "0.05"},
          "0 0 0.09 0 0 0", "0.18 0.19 0.21 1", False, metalness=0.7, roughness=0.35)
    for i in range(5):
        a = i * math.tau / 5.0
        shape(link, f"{prefix}_spoke{i}", "box", {"size": "0.24 0.032 0.025"},
              f"{0.12*math.cos(a):.3f} {0.12*math.sin(a):.3f} 0.075 0 0 {a:.3f}",
              "0.22 0.23 0.26 1", False, metalness=0.75, roughness=0.3)
        shape(link, f"{prefix}_wheel{i}", "cylinder", {"radius": "0.026", "length": "0.024"},
              f"{0.23*math.cos(a):.3f} {0.23*math.sin(a):.3f} 0.026 1.570796 0 {a:.3f}",
              "0.12 0.12 0.13 1", False, roughness=0.8)
    # Pneumatic gas lift column
    shape(link, f"{prefix}_col", "cylinder", {"radius": "0.028", "length": "0.34"},
          "0 0 0.26 0 0 0", "0.2 0.21 0.24 1", True, metalness=0.8, roughness=0.25)
    # Seat cushion + lower pan
    shape(link, f"{prefix}_pan", "box", {"size": "0.46 0.48 0.03"},
          "0.01 0 0.425 0 0 0", "0.16 0.17 0.19 1", False)
    shape(link, f"{prefix}_seat", "box", {"size": "0.47 0.49 0.068"},
          "0.01 0 0.47 0 0 0", tex=seat_tex, collision=True, roughness=0.85)
    # Curved backrest spine & padded back cushion
    shape(link, f"{prefix}_spine", "box", {"size": "0.045 0.06 0.34"},
          "-0.235 0 0.56 0 -0.12 0", "0.22 0.23 0.26 1", False, metalness=0.6)
    shape(link, f"{prefix}_back_frame", "box", {"size": "0.04 0.46 0.46"},
          "-0.22 0 0.72 0 -0.09 0", "0.18 0.19 0.21 1", False)
    shape(link, f"{prefix}_back", "box", {"size": "0.055 0.43 0.42"},
          "-0.195 0 0.72 0 -0.09 0", tex=seat_tex, collision=True, roughness=0.85)
    # Subtle lumbar bolster + top headrest
    shape(link, f"{prefix}_headrest", "box", {"size": "0.05 0.26 0.11"},
          "-0.22 0 0.96 0 -0.08 0", tex=seat_tex, collision=False, roughness=0.85)
    # Armrests
    for i, sy in enumerate((-0.255, 0.255)):
        shape(link, f"{prefix}_arm_post{i}", "box", {"size": "0.035 0.035 0.20"},
              f"-0.02 {sy} 0.54 0 0 0", "0.2 0.21 0.24 1", False, metalness=0.6)
        shape(link, f"{prefix}_arm_pad{i}", "box", {"size": "0.26 0.062 0.028"},
              f"0.02 {sy} 0.645 0 0 0", "0.14 0.15 0.17 1", False, roughness=0.6)


def build_potted_plant(link, prefix="pl"):
    mesh_shape(link, f"{prefix}_pot", "vase_pot.obj", "0 0 0 0 0 0",
               tex="pot_terracotta.png", roughness=0.8)
    shape(link, f"{prefix}_soil", "cylinder", {"radius": "0.14", "length": "0.03"},
          "0 0 0.235 0 0 0", "0.24 0.17 0.11 1", True, roughness=0.95)
    shape(link, f"{prefix}_col", "cylinder", {"radius": "0.155", "length": "0.27"},
          "0 0 0.135 0 0 0", "0 0 0 0", True)
    # Remove accidental extra visual created by collision helper? Make soil/pot clean:
    for child in list(link):
        if child.attrib.get("name") == f"{prefix}_col_visual":
            link.remove(child)
    shape(link, f"{prefix}_stem", "cylinder", {"radius": "0.016", "length": "0.14"},
          "0 0 0.29 0 0 0", "0.26 0.38 0.18 1", False)
    mesh_shape(link, f"{prefix}_leaves", "plant_leaves.obj", "0 0 0 0 0 0",
               tex="leaf_green.png", roughness=0.65)


def build_book(link, name, pose, size_xyz, tex, upright=True):
    sx, sy, sz = size_xyz
    # Pages block slightly inset from covers
    if upright:
        shape(link, f"{name}_pages", "box",
              {"size": f"{sx-0.012:.3f} {sy-0.012:.3f} {sz-0.010:.3f}"},
              pose, "0.94 0.91 0.82 1", True, roughness=0.9)
        px, py, pz, r, p, y = [float(v) for v in pose.split()]
        for i, dy in enumerate((-sy / 2 + 0.005, sy / 2 - 0.005)):
            shape(link, f"{name}_cov{i}", "box",
                  {"size": f"{sx:.3f} 0.010 {sz:.3f}"},
                  f"{px} {py+dy:.4f} {pz} {r} {p} {y}",
                  tex=tex, collision=False, roughness=0.75)
        shape(link, f"{name}_spine", "box",
              {"size": f"0.012 {sy:.3f} {sz:.3f}"},
              f"{px-sx/2+0.006:.4f} {py} {pz} {r} {p} {y}",
              tex=tex, collision=False, roughness=0.7)
    else:
        px, py, pz, r, p, y = [float(v) for v in pose.split()]
        shape(link, f"{name}_pages", "box",
              {"size": f"{sx-0.012:.3f} {sy-0.012:.3f} {sz-0.008:.3f}"},
              pose, "0.94 0.91 0.82 1", False, roughness=0.9)
        for i, dz in enumerate((-sz / 2 + 0.004, sz / 2 - 0.004)):
            shape(link, f"{name}_cov{i}", "box",
                  {"size": f"{sx:.3f} {sy:.3f} 0.008"},
                  f"{px} {py} {pz+dz:.4f} {r} {p} {y}",
                  tex=tex, collision=False, roughness=0.75)


def build_bottle(link, prefix="btl", pose="0 0 0 0 0 0"):
    px, py, pz, r, p, y = [float(v) for v in pose.split()]
    mesh_shape(link, f"{prefix}_body", "bottle_body.obj", pose,
               tex="bottle_label.png", roughness=0.22, metalness=0.05)
    shape(link, f"{prefix}_cap", "cylinder", {"radius": "0.022", "length": "0.024"},
          f"{px} {py} {pz+0.278:.4f} {r} {p} {y}",
          "0.12 0.34 0.78 1", False, roughness=0.35)


def build_mug(link, prefix="mug", pose="0 0 0 0 0 0", color="0.93 0.90 0.84 1"):
    px, py, pz, r, p, y = [float(v) for v in pose.split()]
    shape(link, f"{prefix}_body", "cylinder", {"radius": "0.044", "length": "0.098"},
          f"{px} {py} {pz+0.049:.4f} {r} {p} {y}", color, True, roughness=0.28)
    shape(link, f"{prefix}_coffee", "cylinder", {"radius": "0.038", "length": "0.006"},
          f"{px} {py} {pz+0.096:.4f} {r} {p} {y}", "0.22 0.13 0.07 1", False, roughness=0.15)
    shape(link, f"{prefix}_handle_top", "box", {"size": "0.030 0.012 0.012"},
          f"{px+0.052:.4f} {py} {pz+0.072:.4f} {r} {p} {y}", color, False, roughness=0.28)
    shape(link, f"{prefix}_handle_bot", "box", {"size": "0.030 0.012 0.012"},
          f"{px+0.052:.4f} {py} {pz+0.032:.4f} {r} {p} {y}", color, False, roughness=0.28)
    shape(link, f"{prefix}_handle_side", "box", {"size": "0.012 0.012 0.052"},
          f"{px+0.064:.4f} {py} {pz+0.052:.4f} {r} {p} {y}", color, False, roughness=0.28)


def build():
    ensure_assets()
    sdf = E.Element("sdf", version="1.9")
    world = add(sdf, "world", name="robot_world")
    add(world, "gravity", "0 0 -9.81")

    # Warm indoor office scene ambient & background
    scn = add(world, "scene")
    add(scn, "ambient", "0.40 0.39 0.37 1")
    add(scn, "background", "0.78 0.83 0.88 1")
    add(scn, "shadows", "true")

    for filename, name in (
        ("gz-sim-physics-system", "Physics"),
        ("gz-sim-user-commands-system", "UserCommands"),
        ("gz-sim-scene-broadcaster-system", "SceneBroadcaster"),
        ("gz-sim-sensors-system", "Sensors"),
    ):
        plugin = add(world, "plugin", filename=filename,
                     name="gz::sim::systems::" + name)
        if name == "Sensors":
            add(plugin, "render_engine", "ogre2")

    # Daylight directional sun coming softly through the east/north windows
    sun = add(world, "light", name="sun", type="directional")
    add(sun, "pose", "0 0 10 0 0 0")
    add(sun, "diffuse", "0.78 0.75 0.70 1")
    add(sun, "specular", "0.28 0.28 0.25 1")
    add(sun, "direction", "-0.45 -0.25 -0.85")
    add(sun, "cast_shadows", "true")

    # Two lightweight warm overhead ceiling fill lights (no shadows for WSL2 speed)
    for lname, pos, diff in (
        ("ceiling_west", "0.0 0.0 2.8 0 0 0", "0.48 0.46 0.42 1"),
        ("ceiling_east", "4.4 -0.4 2.8 0 0 0", "0.52 0.50 0.46 1"),
    ):
        lt = add(world, "light", name=lname, type="point")
        add(lt, "pose", pos)
        add(lt, "diffuse", diff)
        add(lt, "specular", "0.25 0.25 0.25 1")
        att = add(lt, "attenuation")
        add(att, "range", "12")
        add(att, "constant", "0.4")
        add(att, "linear", "0.06")
        add(att, "quadratic", "0.01")
        add(lt, "cast_shadows", "false")

    # Warm floor lamp glow
    fl = add(world, "light", name="floor_lamp_glow", type="point")
    add(fl, "pose", "1.02 -2.75 1.32 0 0 0")
    add(fl, "diffuse", "0.70 0.58 0.38 1")
    att = add(fl, "attenuation")
    add(att, "range", "5")
    add(att, "constant", "0.5")
    add(att, "linear", "0.25")
    add(att, "quadratic", "0.08")
    add(fl, "cast_shadows", "false")

    # Ground + warm oak plank floor + woven area rug
    ground = add(world, "model", name="ground")
    add(ground, "static", "true")
    gl = add(ground, "link", name="ground_link")
    shape(gl, "floor", "plane", {"normal": "0 0 1", "size": "20 20"},
          "0 0 0 0 0 0", "0.62 0.52 0.40 1", True)
    # 2x2 m hardwood patches keep texture scale crisp while using few primitives
    for ix in range(5):
        for iy in range(4):
            cx = -1.6 + ix * 1.9
            cy = -2.6 + iy * 1.8
            shape(gl, f"oak_{ix}_{iy}", "box", {"size": "1.9 1.8 0.004"},
                  f"{cx:.2f} {cy:.2f} 0.002 0 0 0",
                  tex="floor_oak.png", collision=False, roughness=0.58)
    # Modern woven area rug in the lounge zone
    shape(gl, "office_rug", "box", {"size": "2.6 1.75 0.006"},
          "0.05 -1.65 0.005 0 0 0",
          tex="rug_woven.png", collision=False, roughness=0.95)

    # Robot car with raised camera mast (z = 0.42 m, slight upward tilt -0.05 rad)
    robot = add(world, "model", name="robot_car")
    body = add(robot, "link", name="body")
    inertia(body, 1.35, (0.0065, 0.012, 0.016), "0 0 0.12 0 0 0")
    shape(body, "chassis", "box", {"size": "0.32 0.22 0.08"},
          "0 0 0.11 0 0 0", "0.12 0.34 0.72 1", True, roughness=0.35, metalness=0.2)
    shape(body, "top_deck", "box", {"size": "0.26 0.18 0.015"},
          "0 0 0.155 0 0 0", "0.16 0.18 0.22 1", False, roughness=0.45)
    # Sensor mast raising camera cleanly to 0.42 m
    shape(body, "cam_mast", "cylinder", {"radius": "0.016", "length": "0.26"},
          "0.10 0 0.285 0 0 0", "0.2 0.22 0.25 1", False, metalness=0.8, roughness=0.3)
    shape(body, "cam_mount", "box", {"size": "0.05 0.07 0.045"},
          f"{CAM_X-0.025:.3f} 0 {CAM_Z:.3f} 0 {CAM_PITCH} 0",
          "0.12 0.13 0.15 1", False, roughness=0.4)
    shape(body, "cam_lens", "cylinder", {"radius": "0.014", "length": "0.02"},
          f"{CAM_X+0.005:.3f} 0 {CAM_Z:.3f} 0 {1.570796+CAM_PITCH:.4f} 0",
          "0.06 0.08 0.12 1", False, roughness=0.1, metalness=0.6)

    camera = add(body, "sensor", name="front_camera", type="camera")
    add(camera, "pose", f"{CAM_X} 0 {CAM_Z} 0 {CAM_PITCH} 0")
    add(camera, "topic", "/camera/image_raw")
    add(camera, "always_on", "true")
    add(camera, "update_rate", 10)
    cam = add(camera, "camera")
    add(cam, "horizontal_fov", str(CAM_HFOV))
    image = add(cam, "image")
    for key, val in (("width", 640), ("height", 480), ("format", "R8G8B8")):
        add(image, key, val)
    clip = add(cam, "clip")
    add(clip, "near", 0.05)
    add(clip, "far", 20)

    # Low obstacle-avoidance lidar remains at chassis height (0.11 m)
    sensor = add(body, "sensor", name="front_range", type="gpu_lidar")
    add(sensor, "pose", "0.17 0 0.11 0 0 0")
    add(sensor, "topic", "/ultrasonic/scan")
    add(sensor, "always_on", "true")
    add(sensor, "update_rate", 10)
    lidar = add(sensor, "lidar")
    horizontal = add(add(lidar, "scan"), "horizontal")
    for key, val in (("samples", 9), ("resolution", 1),
                     ("min_angle", -0.15), ("max_angle", 0.15)):
        add(horizontal, key, val)
    limits = add(lidar, "range")
    for key, val in (("min", 0.02), ("max", 4), ("resolution", 0.01)):
        add(limits, key, val)

    wheels = (("front_left", 0.11, 0.13), ("rear_left", -0.11, 0.13),
              ("front_right", 0.11, -0.13), ("rear_right", -0.11, -0.13))
    joints = []
    for name, x, y in wheels:
        wheel_name = name + "_link"
        joint_name = name + "_joint"
        wheel = add(robot, "link", name=wheel_name)
        add(wheel, "pose", f"{x} {y} 0.06 0 0 0")
        inertia(wheel, 0.1, (0.0001, 0.00018, 0.0001))
        shape(wheel, "wheel", "cylinder", {"radius": "0.06", "length": "0.035"},
              "0 0 0 1.570796 0 0", "0.09 0.09 0.10 1", True, roughness=0.85)
        joint = add(robot, "joint", name=joint_name, type="revolute")
        add(joint, "parent", "body")
        add(joint, "child", wheel_name)
        axis = add(joint, "axis")
        add(axis, "xyz", "0 1 0")
        limit = add(axis, "limit")
        add(limit, "lower", "-1e16")
        add(limit, "upper", "1e16")
        joints.append((name, joint_name))

    drive = add(robot, "plugin", filename="gz-sim-diff-drive-system",
                name="gz::sim::systems::DiffDrive")
    for name, joint in joints:
        add(drive, "left_joint" if "left" in name else "right_joint", joint)
    for key, val in (("wheel_separation", 0.26), ("wheel_radius", 0.06),
                     ("topic", "/cmd_vel"), ("odom_topic", "/wheel_odom")):
        add(drive, key, val)

    truth = add(robot, "plugin", filename="gz-sim-odometry-publisher-system",
                name="gz::sim::systems::OdometryPublisher")
    for key, val in (("odom_topic", "/sim/pose"), ("odom_frame", "world"),
                     ("robot_base_frame", "robot_car/body"),
                     ("tf_topic", "/sim/pose_tf"), ("dimensions", 2),
                     ("odom_publish_frequency", 20)):
        add(truth, key, val)

    def object_link(name, pose):
        model = add(world, "model", name=name)
        add(model, "static", "true")
        add(model, "pose", pose)
        return add(model, "link", name="link")

    # Walls with warm plaster texture + walnut baseboards (west/south kept low for overview)
    for name, x, y, sx, sy, height in (
        ("west", -2.5, 0, 0.12, 7.0, 0.15),
        ("east", 6.5, 0, 0.12, 7.0, 2.35),
        ("south", 2.0, -3.5, 9.0, 0.12, 0.15),
        ("north", 2.0, 3.5, 9.0, 0.12, 2.35),
    ):
        link = object_link("wall_" + name, f"{x} {y} {height/2} 0 0 0")
        shape(link, "wall", "box", {"size": f"{sx} {sy} {height}"},
              "0 0 0 0 0 0", tex="wall_plaster.png", collision=True, roughness=0.92)
        if height > 1.0:
            # Baseboard trim
            tx, ty = (sx + 0.03, sy) if name == "east" else (sx, sy + 0.03)
            shape(link, "baseboard", "box", {"size": f"{tx} {ty} 0.12"},
                  f"0 0 {-height/2+0.06:.3f} 0 0 0",
                  tex="wood_walnut.png", collision=False, roughness=0.6)

    # Window on North wall (above table)
    nw = object_link("window_north", "0.35 3.43 1.48 0 0 0")
    shape(nw, "frame", "box", {"size": "2.12 0.05 1.12"}, "0 0 0 0 0 0",
          "0.95 0.95 0.93 1", False, roughness=0.5)
    shape(nw, "glass", "box", {"size": "2.00 0.02 1.00"}, "0 -0.02 0 0 0 0",
          tex="window_sky.png", collision=False, emissive="0.16 0.20 0.24 1", roughness=0.2)
    shape(nw, "sill", "box", {"size": "2.22 0.14 0.045"}, "0 -0.05 -0.57 0 0 0",
          "0.92 0.92 0.90 1", False, roughness=0.5)

    # Large Window on East wall (behind desk/plant zone)
    ew = object_link("window_east", "6.43 -0.25 1.45 0 0 0")
    shape(ew, "frame", "box", {"size": "0.05 2.42 1.16"}, "0 0 0 0 0 0",
          "0.95 0.95 0.93 1", False, roughness=0.5)
    shape(ew, "glass", "box", {"size": "0.02 2.30 1.04"}, "-0.02 0 0 0 0 0",
          tex="window_sky.png", collision=False, emissive="0.16 0.20 0.24 1", roughness=0.2)
    shape(ew, "sill", "box", {"size": "0.14 2.52 0.045"}, "-0.05 0 -0.59 0 0 0",
          "0.92 0.92 0.90 1", False, roughness=0.5)

    # Paneled wooden office door on North wall (east zone, clear of shelf)
    door = object_link("office_door", "4.05 3.43 1.02 0 0 0")
    shape(door, "trim", "box", {"size": "1.06 0.06 2.12"}, "0 0 0.03 0 0 0",
          tex="wood_walnut.png", collision=False, roughness=0.6)
    shape(door, "panel", "box", {"size": "0.94 0.045 2.04"}, "0 -0.02 0 0 0 0",
          tex="door_wood.png", collision=False, roughness=0.55)
    shape(door, "knob", "sphere", {"radius": "0.032"}, "0.35 -0.075 -0.08 0 0 0",
          "0.82 0.68 0.28 1", False, metalness=0.85, roughness=0.2)

    # Framed abstract artwork on partition_north (west side, facing spawn)
    art = object_link("wall_art_partition", "2.62 1.85 1.30 0 0 0")
    shape(art, "frame", "box", {"size": "0.04 0.78 0.68"}, "0 0 0 0 0 0",
          tex="wood_walnut.png", collision=False, roughness=0.55)
    shape(art, "canvas", "box", {"size": "0.02 0.70 0.60"}, "-0.02 0 0 0 0 0",
          tex="art_abstract.png", collision=False, roughness=0.8)

    # Furniture (all match FURNITURE in scene.py)
    for name, (x, y, sx, sy) in FURNITURE.items():
        if name == "side_chair":
            link = object_link(name, f"{x} {y} 0 0 0 2.65")
            build_office_chair(link, prefix="sidech", seat_tex="fabric_chair.png")
            continue
        if name == "plant_west":
            link = object_link(name, f"{x} {y} 0 0 0 0")
            build_potted_plant(link, prefix="plw")
            continue

        link = object_link(name, f"{x} {y} 0 0 0 0")
        if name.startswith("partition"):
            shape(link, "panel", "box", {"size": f"{sx} {sy} 1.85"},
                  "0 0 0.925 0 0 0", tex="wall_plaster.png", collision=True, roughness=0.9)
            shape(link, "cap", "box", {"size": f"{sx+0.04:.3f} {sy+0.04:.3f} 0.04"},
                  "0 0 1.87 0 0 0", tex="wood_walnut.png", collision=False, roughness=0.55)
            shape(link, "base", "box", {"size": f"{sx+0.03:.3f} {sy+0.03:.3f} 0.11"},
                  "0 0 0.055 0 0 0", tex="wood_walnut.png", collision=False, roughness=0.55)
        elif name == "sofa":
            # Upholstered sofa facing +Y toward the rug and room
            shape(link, "frame", "box", {"size": f"{sx} {sy} 0.16"},
                  "0 0 0.15 0 0 0", tex="wood_walnut.png", collision=True, roughness=0.6)
            for i, (dx, dy) in enumerate(((-0.68, -0.30), (-0.68, 0.30), (0.68, -0.30), (0.68, 0.30))):
                shape(link, f"leg{i}", "cylinder", {"radius": "0.028", "length": "0.09"},
                      f"{dx} {dy} 0.045 0 0 0", tex="wood_walnut.png", collision=False)
            # Three plush seat cushions
            for i, dx in enumerate((-0.44, 0.0, 0.44)):
                shape(link, f"seat{i}", "box", {"size": "0.42 0.62 0.16"},
                      f"{dx} 0.05 0.31 0 0 0", tex="fabric_sofa.png", collision=True, roughness=0.9)
            # Backrest + three back pillows
            shape(link, "back_frame", "box", {"size": f"{sx} 0.14 0.56"},
                  "0 -0.31 0.54 0 0 0", tex="fabric_sofa.png", collision=True, roughness=0.9)
            for i, dx in enumerate((-0.44, 0.0, 0.44)):
                shape(link, f"backc{i}", "box", {"size": "0.42 0.14 0.36"},
                      f"{dx} -0.20 0.58 -0.15 0 0", tex="fabric_sofa.png", collision=False, roughness=0.9)
            # Wide rounded armrests
            for i, dx in enumerate((-0.70, 0.70)):
                shape(link, f"arm{i}", "box", {"size": "0.15 0.76 0.36"},
                      f"{dx} 0 0.41 0 0 0", tex="fabric_sofa.png", collision=True, roughness=0.9)
            # Two terracotta accent throw pillows
            shape(link, "pillow_l", "box", {"size": "0.26 0.10 0.26"},
                  "-0.48 -0.06 0.50 -0.25 0 0.45", tex="fabric_cushion.png", collision=False, roughness=0.9)
            shape(link, "pillow_r", "box", {"size": "0.26 0.10 0.26"},
                  "0.48 -0.06 0.50 -0.25 0 -0.45", tex="fabric_cushion.png", collision=False, roughness=0.9)
        elif name in ("desk", "table"):
            top_tex = "wood_walnut.png" if name == "desk" else "wood_light.png"
            shape(link, "top", "box", {"size": f"{sx} {sy} 0.05"},
                  "0 0 0.715 0 0 0", tex=top_tex, collision=True, roughness=0.45)
            shape(link, "apron", "box", {"size": f"{sx-0.14:.3f} {sy-0.14:.3f} 0.06"},
                  "0 0 0.665 0 0 0", "0.20 0.21 0.23 1", False, metalness=0.5)
            for i, (dx, dy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
                shape(link, f"leg{i}", "box", {"size": "0.055 0.055 0.69"},
                      f"{dx*(sx/2-0.065):.3f} {dy*(sy/2-0.065):.3f} 0.345 0 0 0",
                      "0.22 0.23 0.25 1", True, metalness=0.6, roughness=0.35)
            if name == "desk":
                # Drawer pedestal on right side (facing +Y)
                shape(link, "pedestal", "box", {"size": "0.34 0.58 0.50"},
                      "0.50 -0.02 0.41 0 0 0", tex=top_tex, collision=True, roughness=0.5)
                for i in range(3):
                    z = 0.26 + i * 0.15
                    shape(link, f"drw{i}", "box", {"size": "0.30 0.018 0.12"},
                          f"0.50 0.275 {z:.3f} 0 0 0", "0.34 0.23 0.14 1", False)
                    shape(link, f"hdl{i}", "box", {"size": "0.10 0.022 0.016"},
                          f"0.50 0.295 {z:.3f} 0 0 0", "0.78 0.78 0.80 1", False, metalness=0.85, roughness=0.25)
                # Decorative desk lamp on left-rear corner of desk (clear of upright red book)
                shape(link, "dl_base", "cylinder", {"radius": "0.065", "length": "0.02"},
                      "-0.66 -0.26 0.75 0 0 0", "0.18 0.19 0.22 1", False, metalness=0.7)
                shape(link, "dl_stem1", "cylinder", {"radius": "0.010", "length": "0.24"},
                      "-0.66 -0.26 0.87 -0.14 0.10 0", "0.26 0.27 0.30 1", False, metalness=0.7)
                shape(link, "dl_stem2", "cylinder", {"radius": "0.009", "length": "0.18"},
                      "-0.61 -0.22 1.02 0.22 0.22 0", "0.26 0.27 0.30 1", False, metalness=0.7)
                mesh_shape(link, "dl_shade", "desk_lamp_shade.obj", "-0.56 -0.18 1.00 0.12 0 0",
                           color="0.88 0.72 0.42 1", emissive="0.24 0.18 0.08 1", roughness=0.6)
                # Extra water bottle on right corner of desk for realism
                build_bottle(link, prefix="desk_btl", pose="0.62 0.16 0.74 0 0 0")
                # Extra flat book stack on left edge of desk, clear of upright red book
                build_book(link, "desk_stack_a", "-0.60 0.16 0.76 0 0 0.18",
                           (0.20, 0.15, 0.036), "book_blue.png", upright=False)
                build_book(link, "desk_stack_b", "-0.59 0.16 0.798 0 0 -0.10",
                           (0.18, 0.14, 0.034), "book_green.png", upright=False)
            elif name == "table":
                build_book(link, "tbl_stack_a", "-0.42 0.12 0.76 0 0 -0.12",
                           (0.21, 0.16, 0.036), "book_blue.png", upright=False)
                build_book(link, "tbl_stack_b", "-0.42 0.12 0.798 0 0 0.14",
                           (0.19, 0.14, 0.034), "book_red.png", upright=False)
        elif name == "cabinet":
            shape(link, "case", "box", {"size": f"{sx} {sy} 0.86"},
                  "0 0 0.43 0 0 0", tex="wood_walnut.png", collision=True, roughness=0.55)
            shape(link, "top", "box", {"size": f"{sx+0.03:.3f} {sy+0.03:.3f} 0.035"},
                  "0 0 0.875 0 0 0", tex="wood_walnut.png", collision=False, roughness=0.45)
            for i in range(3):
                shape(link, f"drw{i}", "box", {"size": f"0.018 {sy*0.86:.3f} 0.20"},
                      f"{sx/2+0.008:.3f} 0 {0.19+i*0.24:.3f} 0 0 0", "0.42 0.29 0.19 1", False)
                shape(link, f"hdl{i}", "box", {"size": "0.02 0.14 0.018"},
                      f"{sx/2+0.025:.3f} 0 {0.19+i*0.24:.3f} 0 0 0",
                      "0.80 0.80 0.82 1", False, metalness=0.85, roughness=0.2)
            # Decorative book stack & mug on cabinet
            build_book(link, "cab_bk", "0.04 -0.25 0.91 0 0 0.2",
                       (0.22, 0.16, 0.04), "book_green.png", upright=False)
            build_mug(link, prefix="cab_mug", pose="0.06 0.28 0.89 0 0 0",
                      color="0.88 0.72 0.56 1")
        elif name == "shelf":
            # Tall 5-tier open wooden bookshelf packed with colorful books (facing -X!)
            shape(link, "back", "box", {"size": f"0.03 {sy} 1.92"},
                  f"{sx/2-0.015:.3f} 0 0.96 0 0 0", tex="wood_light.png", collision=True, roughness=0.6)
            for i, dy in enumerate((-sy / 2 + 0.02, sy / 2 - 0.02)):
                shape(link, f"side{i}", "box", {"size": f"{sx} 0.04 1.92"},
                      f"0 {dy:.3f} 0.96 0 0 0", tex="wood_light.png", collision=True, roughness=0.6)
            tier_zs = (0.08, 0.48, 0.88, 1.28, 1.68, 1.90)
            for ti, tz in enumerate(tier_zs):
                shape(link, f"tier{ti}", "box", {"size": f"{sx} {sy} 0.035"},
                      f"0 0 {tz:.3f} 0 0 0", tex="wood_light.png", collision=False, roughness=0.55)
            # Populate shelves with standing books facing into the office (-X)
            book_texs = ("book_red.png", "book_blue.png", "book_green.png")
            for ti in range(4):
                bz = tier_zs[ti] + 0.018
                for bi in range(9):
                    by = -0.56 + bi * 0.135
                    if (ti + bi) % 5 == 0:
                        continue  # natural gap
                    bh = 0.24 + ((ti * 3 + bi * 7) % 4) * 0.022
                    bt = 0.042 + ((ti + bi) % 3) * 0.010
                    btex = book_texs[(ti + bi) % 3]
                    shape(link, f"sb_{ti}_{bi}", "box",
                          {"size": f"0.22 {bt:.3f} {bh:.3f}"},
                          f"-0.02 {by:.3f} {bz+bh/2:.3f} 0 0 0",
                          tex=btex, collision=False, roughness=0.75)

    def target_link(name, yaw=0.0):
        x, y, z, _, _ = TARGETS[name]
        return object_link("target_" + name, f"{x} {y} {z} 0 0 {yaw}")

    # 1. Primary water bottle on the table (front edge, super visible)
    btl = target_link("bottle")
    build_bottle(btl, prefix="tbl_btl", pose="0 0 0 0 0 0")

    # 2. Primary book on the desk (bold upright red hardcover facing +Y toward robot!)
    bk = target_link("book", yaw=1.5708)
    build_book(bk, "desk_book", "0 0 0.125 0 -0.14 0", (0.19, 0.055, 0.24), "book_red.png", upright=True)
    # Add small brass bookend behind it
    shape(bk, "bookend", "box", {"size": "0.09 0.09 0.012"},
          "0 -0.05 0.006 0 0 0", "0.22 0.24 0.28 1", False, metalness=0.8)

    # 3. Ceramic cup on the table
    cup = target_link("cup")
    build_mug(cup, prefix="tbl_mug", pose="0 0 0 0 0 0.6", color="0.95 0.92 0.86 1")

    # 4. Primary ergonomic office chair (angled toward walkway for flattering 3/4 view)
    ch = target_link("chair", yaw=-2.35)
    build_office_chair(ch, prefix="mainch", seat_tex="fabric_chair.png")

    # 5. Classic soccer ball on the floor near lounge rug
    ball = target_link("ball")
    shape(ball, "sphere", "sphere", {"radius": "0.12"}, "0 0 0.12 0 0 0",
          tex="soccer_ball.png", collision=True, roughness=0.45)

    # 6. Potted plant with sculpted terracotta pot + fanned leaves
    plant = target_link("plant")
    build_potted_plant(plant, prefix="mainpl")

    # 7. Laptop on desk facing +Y toward walkway (open screen showing bright UI!)
    lap = target_link("laptop", yaw=1.5708)
    shape(lap, "base", "box", {"size": "0.23 0.32 0.016"}, "0 0 0.008 0 0 0",
          "0.68 0.70 0.74 1", False, metalness=0.75, roughness=0.25)
    shape(lap, "kbd", "box", {"size": "0.14 0.27 0.004"}, "-0.02 0 0.018 0 0 0",
          tex="keyboard_top.png", collision=False, roughness=0.55)
    shape(lap, "lid", "box", {"size": "0.012 0.32 0.22"}, "-0.115 0 0.118 0 -0.22 0",
          "0.58 0.60 0.65 1", False, metalness=0.7, roughness=0.3)
    shape(lap, "screen", "box", {"size": "0.004 0.29 0.19"}, "-0.106 0 0.118 0 -0.22 0",
          tex="laptop_screen.png", collision=False, emissive="0.35 0.38 0.42 1", roughness=0.2)

    # 8. Monitor on desk facing +Y toward walkway
    mon = target_link("monitor", yaw=1.5708)
    shape(mon, "base", "box", {"size": "0.16 0.22 0.014"}, "0 0 0.007 0 0 0",
          "0.16 0.17 0.20 1", False, metalness=0.65, roughness=0.35)
    shape(mon, "stand", "box", {"size": "0.028 0.065 0.14"}, "-0.04 0 0.08 0 0 0",
          "0.20 0.22 0.25 1", False, metalness=0.7, roughness=0.3)
    shape(mon, "frame", "box", {"size": "0.026 0.54 0.32"}, "-0.01 0 0.26 0 0 0",
          "0.10 0.11 0.13 1", False, roughness=0.4)
    shape(mon, "panel", "box", {"size": "0.006 0.50 0.285"}, "0.006 0 0.262 0 0 0",
          tex="monitor_screen.png", collision=False, emissive="0.38 0.42 0.46 1", roughness=0.18)

    # 9. Mechanical keyboard on desk tilted gently toward +Y camera so keys are visible
    kbd = target_link("keyboard", yaw=0.0)
    shape(kbd, "case", "box", {"size": "0.42 0.15 0.024"}, "0 0 0.032 -0.28 0 0",
          "0.18 0.20 0.24 1", False, roughness=0.5)
    shape(kbd, "keys", "box", {"size": "0.405 0.138 0.008"}, "0 0.004 0.046 -0.28 0 0",
          tex="keyboard_top.png", collision=False, roughness=0.55)

    # 10. Floor lamp next to sofa
    lamp = target_link("lamp")
    shape(lamp, "base", "cylinder", {"radius": "0.16", "length": "0.032"},
          "0 0 0.016 0 0 0", "0.22 0.23 0.25 1", True, metalness=0.8, roughness=0.25)
    shape(lamp, "pole", "cylinder", {"radius": "0.015", "length": "1.28"},
          "0 0 0.66 0 0 0", "0.24 0.25 0.27 1", True, metalness=0.8, roughness=0.25)
    mesh_shape(lamp, "shade", "lamp_shade.obj", "0 0 1.24 0 0 0",
               color="0.90 0.78 0.52 1", emissive="0.22 0.16 0.08 1", roughness=0.65)

    # 11. Navy canvas backpack leaning near north walkway (clean flush silhouette)
    bp = target_link("backpack", yaw=-1.5708)
    shape(bp, "body", "box", {"size": "0.16 0.30 0.36"}, "0 0 0.18 0 0 0",
          tex="backpack_fabric.png", collision=True, roughness=0.88)
    shape(bp, "top_cap", "cylinder", {"radius": "0.08", "length": "0.30"},
          "0 0 0.36 1.570796 0 0", "0.22 0.30 0.42 1", False, roughness=0.88)
    shape(bp, "pocket", "box", {"size": "0.045 0.24 0.17"}, "0.095 0 0.12 0 0 0",
          "0.20 0.28 0.40 1", False, roughness=0.88)
    shape(bp, "zipper", "box", {"size": "0.008 0.20 0.012"}, "0.119 0 0.18 0 0 0",
          "0.82 0.72 0.36 1", False, metalness=0.8, roughness=0.3)
    shape(bp, "handle", "box", {"size": "0.02 0.10 0.03"}, "0 0 0.45 0 0 0",
          "0.52 0.36 0.22 1", False, roughness=0.7)
    for i, sy in enumerate((-0.09, 0.09)):
        shape(bp, f"strap{i}", "box", {"size": "0.025 0.045 0.32"},
              f"-0.092 {sy} 0.19 0 0 0", "0.16 0.20 0.26 1", False, roughness=0.9)

    # 12. Umbrella in stand with ribbed dome canopy
    umb = target_link("umbrella")
    shape(umb, "base", "cylinder", {"radius": "0.14", "length": "0.04"},
          "0 0 0.02 0 0 0", "0.24 0.25 0.27 1", True, metalness=0.7)
    shape(umb, "pole", "cylinder", {"radius": "0.014", "length": "1.18"},
          "0 0 0.61 0 0 0", "0.52 0.54 0.58 1", True, metalness=0.85, roughness=0.25)
    mesh_shape(umb, "canopy", "umbrella_canopy.obj", "0 0 0 0 0 0",
               color="0.68 0.16 0.26 1", roughness=0.55)

    E.indent(sdf)
    E.ElementTree(sdf).write(
        Path(__file__).with_name("world.sdf"),
        encoding="utf-8",
        xml_declaration=True,
    )
    print("Wrote world.sdf successfully.")


if __name__ == "__main__":
    build()
