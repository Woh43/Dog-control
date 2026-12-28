"""Convert only this project's primitive-collision URDF, retaining full inertias."""

from xml.etree import ElementTree as ET

from trial import DESC, ROOT


def model():
    urdf = ET.parse(DESC / "custom_dog_gazebo_point_foot.urdf")
    mj = ET.Element("mujoco", model="custom_dog")
    add = ET.SubElement
    add(mj, "compiler", angle="radian")
    add(mj, "option", timestep=".001", integrator="implicitfast", cone="elliptic")
    world = add(mj, "worldbody")
    add(world, "geom", type="plane", size="0 0 .1", contype="1", conaffinity="2")
    links = {link.get("name"): link for link in urdf.findall("link")}

    def body(parent, name, offset):
        link = links[name]
        node = add(parent, "body", name=name, pos=offset)
        inertial = link.find("inertial")
        origin = inertial.find("origin")
        if origin.get("rpy", "0 0 0") != "0 0 0":
            raise ValueError("expected body-aligned URDF inertia")
        full = " ".join(
            inertial.find("inertia").attrib[k] for k in ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"]
        )
        add(
            node,
            "inertial",
            pos=origin.get("xyz"),
            mass=inertial.find("mass").get("value"),
            fullinertia=full,
        )
        for collision in link.findall("collision"):
            (geom,) = collision.find("geometry")
            if geom.tag == "box":
                size = " ".join(str(float(x) / 2) for x in geom.get("size").split())
            elif geom.tag == "sphere":
                size = geom.get("radius")
            elif geom.tag == "cylinder":
                size = geom.get("radius") + " " + str(float(geom.get("length")) / 2)
            else:
                raise ValueError("primitive collision geometry required")
            pose = collision.find("origin")
            add(
                node,
                "geom",
                type=geom.tag,
                size=size,
                pos=pose.get("xyz"),
                euler=pose.get("rpy"),
                contype="2",
                conaffinity="1",
                solref=".005 1",
                solimp=".95 .99 .001",
            )
        return node

    nodes = {"base": body(world, "base", "0 0 .055")}
    add(nodes["base"], "freejoint")
    add(nodes["base"], "site", name="imu", size=".001")
    sensor = add(mj, "sensor")
    add(sensor, "gyro", site="imu")
    add(sensor, "accelerometer", site="imu")
    for joint in urdf.findall("joint"):
        if joint.find("origin").get("rpy") != "0 0 0":
            raise ValueError("unexpected joint rotation")
        child = joint.find("child").get("link")
        nodes[child] = body(
            nodes[joint.find("parent").get("link")], child, joint.find("origin").get("xyz")
        )
        if joint.get("type") == "fixed":
            continue
        limits = joint.find("limit")
        add(
            nodes[child],
            "joint",
            name=joint.get("name"),
            type="hinge",
            axis=joint.find("axis").get("xyz"),
            limited="true",
            range=limits.get("lower") + " " + limits.get("upper"),
            user=limits.get("effort"),
        )
    return ET.tostring(mj, encoding="unicode")


def command(path, motor):
    (path / "model.xml").write_text(model())
    return [
        str(ROOT / "build/dog-mj/dog_mj"),
        str(path / "model.xml"),
        str(path / "controllers.yaml"),
        str(motor["delay_ms"]),
        *map(str, motor["coulomb"]),
        *map(str, motor["viscous"]),
    ]
