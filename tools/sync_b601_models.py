"""Update both fixed-gripper stages from a local Seeed reBot-DevArm checkout.

The fit uses exactly six scalar joints and the name end_link. Keep this
project's meshes for the closed gripper, body names and collision groups.
Do not turn an earlier identification into a new measurement.
"""

import argparse
from copy import deepcopy
from hashlib import sha256
from math import isclose
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin

ROOT = Path(__file__).resolve().parents[1]
STAGES = ("Static-Parameter-Identification", "Dynamic-Parameter-Identification")
MODELS = {
    "RS": ("reBot-B601-RS_fixend", "ReBot_Arm_RS_sim", "gripper_end", "convert_to_mjcf.py"),
    "DM": ("reBot-B601_DM_fixend", "reBot-DevArm_fixend", "end_link", "convert_dm_to_mjcf.py"),
}
# Seeed-Projects/reBot-DevArm, 1919ee616ff7fbdb773c52b456fd2060cbef45d7
SOURCES = {
    "RS": "fd95de121e96c9249b1121e06a3beb4c2283a351d1e38266fb2d3679bde3bbc6",
    "DM": "c1ed4ef81d897c143cf6da80321bee00c2a8c863846bf238aa10c867c1230af8",
}


def fixed_model(root):
    """Lock the fingers and the visual mimic gear at zero travel."""
    robot = deepcopy(root)
    for joint in robot.findall("joint"):
        if joint.get("type") == "prismatic" or joint.get("name") == "pinion_joint":
            joint.set("type", "fixed")
            for tag in ("axis", "limit", "mimic"):
                if joint.find(tag) is not None:
                    joint.remove(joint.find(tag))
    model = pin.buildModelFromXML(ET.tostring(robot, encoding="unicode"))
    if list(model.names)[1:] != [f"joint{i}" for i in range(1, 7)] or model.nq != 6:
        raise ValueError("Expected the six B601 joints")
    return model


def gripper_inertia(source, tcp):
    # Pinocchio applies all rotations and parallel-axis shifts in the fixed
    # subtree. Exclude link6 because it keeps its own inertia in the output.
    robot = deepcopy(source)
    wrist = robot.find("link[@name='link6']")
    wrist.remove(wrist.find("inertial"))
    model = fixed_model(robot)
    frame = model.frames[model.getFrameId(tcp)]
    inertia = frame.placement.actInv(model.inertias[6])
    element = ET.Element("inertial")
    ET.SubElement(element, "origin", xyz=" ".join(f"{v:.14g}" for v in inertia.lever), rpy="0 0 0")
    ET.SubElement(element, "mass", value=f"{inertia.mass:.14g}")
    matrix = inertia.inertia
    ET.SubElement(element, "inertia", {
        "i" + "xyz"[i] + "xyz"[j]: f"{matrix[i, j]:.14g}"
        for i in range(3) for j in range(i, 3)
    })
    return element


def adapt(source, arm, path):
    tcp = MODELS[arm][2]
    out = ET.parse(path).getroot()
    for link in out.findall("link"):
        name = link.get("name")
        if name == "end_link":
            inertial = gripper_inertia(source, tcp)
            # Pinocchio builds can round a transformed product of inertia
            # differently at the 14th significant digit. Avoid changing the
            # URDF checksum when the stored tensor already agrees to that precision.
            tensor = inertial.find("inertia")
            for key, value in tensor.items():
                previous = link.find("inertial/inertia").get(key)
                if previous is not None and isclose(float(previous), float(value), rel_tol=1e-13):
                    tensor.set(key, previous)
        else:
            inertial = deepcopy(source.find(f"link[@name='{name}']/inertial"))
        link.remove(link.find("inertial"))
        link.insert(0, inertial)
        # Existing RS link1 meshes are expressed about the old off-axis J1.
        if arm == "RS" and name == "link1":
            for geom in link.findall("visual") + link.findall("collision"):
                geom.find("origin").set("xyz", "-0.00034283 -0.00098683 0")
        if arm == "DM":
            for mesh in link.findall(".//mesh"):
                mesh.set("filename", "../meshes/" + Path(mesh.get("filename")).name)
    for joint in out.findall("joint"):
        name = joint.get("name")
        src = "j_gripper_end" if arm == "RS" and name == "end_joint" else name
        original = source.find(f"joint[@name='{src}']")
        for tag in ("origin", "axis", "limit"):
            if original.find(tag) is not None:
                joint.find(tag).attrib = original.find(tag).attrib.copy()
    ET.indent(out)
    return ET.tostring(out, encoding="utf-8", xml_declaration=True) + b"\n"


def verify(source, tcp, path):
    import mujoco

    full = fixed_model(source)
    fit = pin.buildModelFromUrdf(str(path))
    for mesh in ET.parse(path).iter("mesh"):
        asset = path.parent / mesh.get("filename")
        if not asset.is_file():
            raise FileNotFoundError(asset)
    sim = mujoco.MjModel.from_xml_path(str(path.with_suffix(".xml")))
    if (sim.nq != 6 or sim.nv != 6 or sim.nu != 6 or list(fit.names) != list(full.names)
            or [sim.joint(i).name for i in range(6)] != list(full.names)[1:]):
        raise ValueError("MJCF must have six joints and six motors")
    lo, hi = full.lowerPositionLimit, full.upperPositionLimit
    np.testing.assert_allclose(sim.jnt_range, np.column_stack((lo, hi)), atol=1e-12, rtol=0)
    for field in ("lowerPositionLimit", "upperPositionLimit", "effortLimit", "velocityLimit"):
        np.testing.assert_array_equal(getattr(full, field), getattr(fit, field))
    ref, actual = full.createData(), fit.createData()
    data = mujoco.MjData(sim)
    for q in [np.zeros(6), *np.random.default_rng(601).uniform(lo, hi, (32, 6))]:
        pin.framesForwardKinematics(full, ref, q)
        pin.framesForwardKinematics(fit, actual, q)
        data.qpos[:] = q
        mujoco.mj_forward(sim, data)
        pose = ref.oMf[full.getFrameId(tcp)]
        np.testing.assert_allclose(actual.oMf[fit.getFrameId("end_link")].homogeneous,
                                   pose.homogeneous, atol=1e-12, rtol=0)
        np.testing.assert_allclose(data.body("end_link").xpos, pose.translation, atol=1e-10, rtol=0)
        np.testing.assert_allclose(data.body("end_link").xmat.reshape(3, 3), pose.rotation,
                                   atol=1e-10, rtol=0)
        gravity = pin.computeGeneralizedGravity(full, ref, q)
        np.testing.assert_allclose(pin.computeGeneralizedGravity(fit, actual, q), gravity, atol=1e-11)
        np.testing.assert_allclose(pin.crba(full, ref, q), pin.crba(fit, actual, q), atol=1e-11)
        np.testing.assert_allclose(data.qfrc_bias, gravity, atol=1e-8)
    print(f"Verified {path.relative_to(ROOT)} at 33 configurations")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path, help="path to Seeed-Projects/reBot-DevArm")
    parser.add_argument("--check", action="store_true", help="verify without writing files")
    args = parser.parse_args()
    for arm, (directory, stem, tcp, converter) in MODELS.items():
        path = args.checkout / "reBot_Arm_description" / arm / "urdf" / f"reBot_Arm_{arm}.urdf"
        content = path.read_bytes().replace(b"\r\n", b"\n")
        if sha256(content).hexdigest() != SOURCES[arm]:
            raise ValueError(f"Review the changed upstream {arm} URDF before updating its digest")
        source = ET.fromstring(content)
        for stage in STAGES:
            target = ROOT / stage / directory / "urdf" / (stem + ".urdf")
            if not args.check:
                target.write_bytes(adapt(source, arm, target))
                subprocess.run([sys.executable, str(target.with_name(converter))], check=True)
                mjcf = target.with_suffix(".xml")
                mjcf.write_bytes(mjcf.read_bytes().replace(b"\r\n", b"\n"))
            verify(source, tcp, target)


if __name__ == "__main__":
    main()
