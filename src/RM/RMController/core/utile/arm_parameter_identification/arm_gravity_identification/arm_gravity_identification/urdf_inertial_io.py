"""URDF inertial read/write helpers."""

import os
from typing import Dict, Sequence
import xml.etree.ElementTree as ET

import numpy as np


def read_urdf_link_inertials(
    urdf_path: str,
    link_names: Sequence[str],
) -> Dict[str, tuple[float, np.ndarray]]:
    """Read mass and COM from URDF inertial elements for selected links."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    result = {}
    for link_name in link_names:
        link = _find_link(root, link_name)
        inertial = link.find('inertial')
        if inertial is None:
            raise ValueError(f"Link '{link_name}' has no inertial element")
        mass_element = inertial.find('mass')
        if mass_element is None or mass_element.get('value') is None:
            raise ValueError(f"Link '{link_name}' inertial has no mass value")
        origin_element = inertial.find('origin')
        xyz_text = '0 0 0'
        if origin_element is not None and origin_element.get('xyz') is not None:
            xyz_text = origin_element.get('xyz')
        result[link_name] = (
            float(mass_element.get('value')),
            _parse_xyz(xyz_text, f"Link '{link_name}' inertial origin xyz"),
        )
    return result


def write_urdf_link_inertials(
    input_urdf_path: str,
    output_urdf_path: str,
    link_values: Dict[str, tuple[float, Sequence[float]]],
) -> None:
    """Write selected link mass and COM values into a copy of the input URDF."""
    tree = ET.parse(input_urdf_path)
    root = tree.getroot()
    for link_name, (mass, com) in link_values.items():
        link = _find_link(root, link_name)
        inertial = link.find('inertial')
        if inertial is None:
            raise ValueError(f"Link '{link_name}' has no inertial element")

        mass_element = inertial.find('mass')
        if mass_element is None:
            mass_element = ET.SubElement(inertial, 'mass')
        mass_element.set('value', _format_float(float(mass)))

        origin_element = inertial.find('origin')
        if origin_element is None:
            origin_element = ET.Element('origin')
            inertial.insert(0, origin_element)
        if origin_element.get('rpy') is None:
            origin_element.set('rpy', '0 0 0')
        origin_element.set('xyz', _format_xyz(com))

    output_dir = os.path.dirname(os.path.abspath(output_urdf_path))
    os.makedirs(output_dir, exist_ok=True)
    tree.write(output_urdf_path, encoding='utf-8', xml_declaration=True)


def _find_link(root: ET.Element, link_name: str) -> ET.Element:
    for link in root.findall('link'):
        if link.get('name') == link_name:
            return link
    raise ValueError(f"Link '{link_name}' does not exist in URDF")


def _parse_xyz(text: str, context: str) -> np.ndarray:
    parts = text.split()
    if len(parts) != 3:
        raise ValueError(f'{context} must contain exactly 3 numbers')
    try:
        return np.asarray([float(value) for value in parts], dtype=float)
    except ValueError as exc:
        raise ValueError(f'{context} contains a non-numeric value') from exc


def _format_float(value: float) -> str:
    return format(value, '.12g')


def _format_xyz(values: Sequence[float]) -> str:
    array = np.asarray(values, dtype=float)
    if array.shape != (3,):
        raise ValueError(f'COM value must have shape (3,), got {array.shape}')
    return ' '.join(_format_float(float(value)) for value in array)
