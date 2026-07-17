#!/usr/bin/env python3
from __future__ import annotations

import copy
import shutil
import xml.etree.ElementTree as ET
from math import cos, sin
from pathlib import Path

import numpy as np
import trimesh


SRC_ROOT = Path(__file__).resolve().parents[2]
SOURCE_ROOT = SRC_ROOT / "openflex_urdf"
SOURCE_URDF = SOURCE_ROOT / "openflex_description" / "openflex_urdf.urdf"
PACKAGE_ROOT = Path(__file__).resolve().parents[1] / "openflex_sim_pybullet"
TARGET_MESHES = PACKAGE_ROOT / "meshes"
TARGET_PYBULLET_MESHES = PACKAGE_ROOT / "pybullet_meshes"
TARGET_URDF = PACKAGE_ROOT / "models" / "openflex_pybullet.urdf"
TARGET_COLLISION_URDF = PACKAGE_ROOT / "models" / "openflex_pybullet_collision.urdf"
MESH_PACKAGES = [
    "swerve_description",
    "lift_slide_description",
    "openarmx_description",
    "openarmx_head_description",
]


def copy_meshes() -> None:
    TARGET_MESHES.mkdir(parents=True, exist_ok=True)
    for package in MESH_PACKAGES:
        source = SOURCE_ROOT / package / "meshes"
        target = TARGET_MESHES / package / "meshes"
        if not source.exists():
            raise FileNotFoundError(source)
        if target.exists():
            shutil.rmtree(target)
        shutil.copytree(source, target)


def rewrite_urdf() -> None:
    if TARGET_PYBULLET_MESHES.exists():
        shutil.rmtree(TARGET_PYBULLET_MESHES)
    TARGET_PYBULLET_MESHES.mkdir(parents=True, exist_ok=True)

    visual_tree = ET.parse(SOURCE_URDF)
    visual_root = visual_tree.getroot()
    remove_collisions(visual_root)
    split_head_visuals(visual_root)
    rewrite_visual_meshes(visual_root)

    collision_tree = ET.parse(SOURCE_URDF)
    collision_root = collision_tree.getroot()
    replace_mesh_collisions_with_boxes(collision_root)
    add_head_visual_collisions(collision_root)
    split_head_visuals(collision_root)
    rewrite_visual_meshes(collision_root)

    TARGET_URDF.parent.mkdir(parents=True, exist_ok=True)
    visual_tree.write(TARGET_URDF, encoding="utf-8", xml_declaration=True)
    collision_tree.write(TARGET_COLLISION_URDF, encoding="utf-8", xml_declaration=True)


def rewrite_visual_meshes(root: ET.Element) -> None:
    for visual in root.iter("visual"):
        for mesh in visual.iter("mesh"):
            rewrite_mesh_reference(mesh)


def rewrite_mesh_reference(mesh: ET.Element) -> None:
    filename = mesh.attrib.get("filename", "")
    if not filename.startswith("package://"):
        return
    package_path = filename.removeprefix("package://")
    package, _, relative_path = package_path.partition("/")
    if not package or not relative_path:
        raise ValueError(f"Unsupported mesh URI: {filename}")
    generated_mesh = export_pybullet_mesh(package, relative_path, mesh.attrib.get("scale"))
    mesh.attrib["filename"] = f"../pybullet_meshes/{generated_mesh.name}"
    if has_negative_scale(mesh.attrib.get("scale")):
        mesh.attrib["scale"] = "1 1 1"


def remove_collisions(root: ET.Element) -> None:
    for link in root.iter("link"):
        for collision in list(link.findall("collision")):
            link.remove(collision)


def split_head_visuals(root: ET.Element) -> None:
    head_links = {"head_base_link", "head_pitch_link", "head_yaw_link"}
    new_elements: list[ET.Element] = []
    for link in list(root.findall("link")):
        link_name = link.attrib.get("name", "")
        if link_name not in head_links:
            continue

        visuals = list(link.findall("visual"))
        for visual_index, visual in enumerate(visuals):
            link.remove(visual)

            visual_link_name = f"{link_name}_visual_{visual_index}"
            visual_link = ET.Element("link", {"name": visual_link_name})
            visual_link.append(copy.deepcopy(visual))
            inertial = ET.SubElement(visual_link, "inertial")
            ET.SubElement(inertial, "origin", {"rpy": "0 0 0", "xyz": "0 0 0"})
            ET.SubElement(inertial, "mass", {"value": "1e-6"})
            ET.SubElement(
                inertial,
                "inertia",
                {
                    "ixx": "1e-9",
                    "ixy": "0",
                    "ixz": "0",
                    "iyy": "1e-9",
                    "iyz": "0",
                    "izz": "1e-9",
                },
            )
            new_elements.append(visual_link)

            fixed_joint = ET.Element(
                "joint",
                {"name": f"{visual_link_name}_joint", "type": "fixed"},
            )
            ET.SubElement(fixed_joint, "parent", {"link": link_name})
            ET.SubElement(fixed_joint, "child", {"link": visual_link_name})
            ET.SubElement(fixed_joint, "origin", {"rpy": "0 0 0", "xyz": "0 0 0"})
            new_elements.append(fixed_joint)

    for element in new_elements:
        root.append(element)


def replace_mesh_collisions_with_boxes(root: ET.Element) -> None:
    for collision in root.iter("collision"):
        geometry = collision.find("geometry")
        if geometry is None:
            continue
        mesh = geometry.find("mesh")
        if mesh is None:
            continue
        filename = mesh.attrib.get("filename", "")
        if not filename.startswith("package://"):
            continue

        package_path = filename.removeprefix("package://")
        package, _, relative_path = package_path.partition("/")
        if not package or not relative_path:
            raise ValueError(f"Unsupported collision mesh URI: {filename}")

        center, size = mesh_bounds(package, relative_path, mesh.attrib.get("scale"))
        origin = collision.find("origin")
        if origin is None:
            origin = ET.Element("origin")
            collision.insert(0, origin)
        old_xyz = parse_xyz(origin.attrib.get("xyz"))
        old_rpy = parse_xyz(origin.attrib.get("rpy"))
        new_xyz = old_xyz + rpy_matrix(old_rpy).dot(center)
        origin.attrib["xyz"] = format_xyz(new_xyz)
        origin.attrib.setdefault("rpy", format_xyz(old_rpy))

        for child in list(geometry):
            geometry.remove(child)
        ET.SubElement(geometry, "box", {"size": format_xyz(size)})


def add_head_visual_collisions(root: ET.Element) -> None:
    head_links = {"head_base_link", "head_pitch_link", "head_yaw_link"}
    for link in root.findall("link"):
        if link.attrib.get("name") not in head_links:
            continue

        for visual_index, visual in enumerate(link.findall("visual")):
            mesh = visual.find("./geometry/mesh")
            if mesh is None:
                continue
            filename = mesh.attrib.get("filename", "")
            if not filename.startswith("package://"):
                continue

            package_path = filename.removeprefix("package://")
            package, _, relative_path = package_path.partition("/")
            if not package or not relative_path:
                raise ValueError(f"Unsupported visual mesh URI: {filename}")

            center, size = mesh_bounds(package, relative_path, mesh.attrib.get("scale"))
            visual_origin = visual.find("origin")
            old_xyz = parse_xyz(
                visual_origin.attrib.get("xyz") if visual_origin is not None else None
            )
            old_rpy = parse_xyz(
                visual_origin.attrib.get("rpy") if visual_origin is not None else None
            )
            new_xyz = old_xyz + rpy_matrix(old_rpy).dot(center)

            collision = ET.SubElement(
                link,
                "collision",
                {"name": f"{link.attrib['name']}_visual_box_{visual_index}"},
            )
            ET.SubElement(
                collision,
                "origin",
                {"xyz": format_xyz(new_xyz), "rpy": format_xyz(old_rpy)},
            )
            geometry = ET.SubElement(collision, "geometry")
            ET.SubElement(geometry, "box", {"size": format_xyz(size)})


def mesh_bounds(
    package: str,
    relative_path: str,
    scale_text: str | None,
) -> tuple[np.ndarray, np.ndarray]:
    source = SOURCE_ROOT / package / relative_path
    if not source.exists():
        raise FileNotFoundError(source)
    mesh = trimesh.load(source, force="mesh", process=False)
    if isinstance(mesh, trimesh.Scene):
        mesh = trimesh.util.concatenate(tuple(mesh.dump()))
    if mesh.is_empty:
        raise ValueError(f"Empty mesh: {source}")

    scale = np.asarray(parse_scale(scale_text), dtype=float)
    bounds = mesh.bounds * scale
    lower = np.minimum(bounds[0], bounds[1])
    upper = np.maximum(bounds[0], bounds[1])
    center = (lower + upper) / 2.0
    size = np.maximum(upper - lower, 0.001)
    return center, size


def parse_xyz(text: str | None) -> np.ndarray:
    if not text:
        return np.zeros(3)
    values = np.asarray([float(part) for part in text.split()], dtype=float)
    if values.shape != (3,):
        raise ValueError(f"Expected 3 values, got: {text}")
    return values


def format_xyz(values: np.ndarray) -> str:
    return " ".join(f"{float(value):.9g}" for value in values)


def rpy_matrix(rpy: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = rpy
    cr, sr = cos(roll), sin(roll)
    cp, sp = cos(pitch), sin(pitch)
    cy, sy = cos(yaw), sin(yaw)
    return np.asarray(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def export_pybullet_mesh(package: str, relative_path: str, scale_text: str | None) -> Path:
    source = SOURCE_ROOT / package / relative_path
    if not source.exists():
        raise FileNotFoundError(source)

    scale = parse_scale(scale_text)
    slug = mesh_slug(package, relative_path, scale if any(v < 0 for v in scale) else None)
    target = TARGET_PYBULLET_MESHES / f"{slug}.obj"
    if target.exists():
        return target

    mesh = trimesh.load(source, force="mesh", process=False)
    if isinstance(mesh, trimesh.Scene):
        mesh = trimesh.util.concatenate(tuple(mesh.dump()))
    if mesh.is_empty:
        raise ValueError(f"Empty mesh: {source}")
    if any(v < 0 for v in scale):
        mesh.apply_scale(scale)
    mesh.export(target)
    return target


def parse_scale(scale_text: str | None) -> tuple[float, float, float]:
    if not scale_text:
        return (1.0, 1.0, 1.0)
    values = tuple(float(part) for part in scale_text.split())
    if len(values) != 3:
        raise ValueError(f"Unsupported mesh scale: {scale_text}")
    return values


def has_negative_scale(scale_text: str | None) -> bool:
    return any(value < 0 for value in parse_scale(scale_text))


def mesh_slug(
    package: str,
    relative_path: str,
    baked_scale: tuple[float, float, float] | None,
) -> str:
    raw = f"{package}_{relative_path}"
    if baked_scale is not None:
        raw += "_" + "_".join(f"{value:g}" for value in baked_scale)
    return "".join(char if char.isalnum() else "_" for char in raw)


def main() -> None:
    copy_meshes()
    rewrite_urdf()
    print(f"Wrote {TARGET_URDF}")
    print(f"Wrote {TARGET_COLLISION_URDF}")
    print(f"Copied mesh packages into {TARGET_MESHES}")


if __name__ == "__main__":
    main()
