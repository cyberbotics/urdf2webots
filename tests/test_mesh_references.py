"""Regression tests for converted mesh references."""
import re
import tempfile
import unittest
from pathlib import Path

from urdf2webots.importer import convertUrdfContent


class TestMeshReferences(unittest.TestCase):
    def test_distinct_meshes_with_the_same_basename(self):
        """Visual and collision meshes keep their own URLs, including repeated references."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for kind in ('visual', 'collision'):
                with self.subTest(kind=kind):
                    parts = ''.join(
                        f'<{kind}><geometry><mesh filename="{folder}/wheel.obj"/></geometry></{kind}>'
                        for folder in ('left', 'right', 'left')
                    )
                    source = f'<robot name="wheels"><link name="base">{parts}</link></robot>'
                    output = root / f'{kind}.proto'
                    convertUrdfContent(source, output=str(output), relativePathPrefix=directory)
                    result = output.read_text()
                    references = re.findall(
                        r'DEF (\S+) (?:CadShape|Mesh) \{\s+url "(left|right)/wheel\.obj"', result
                    )
                    self.assertEqual([folder for _, folder in references], ['left', 'right'])
                    left_name, right_name = [name for name, _ in references]
                    self.assertNotEqual(left_name, right_name)
                    self.assertRegex(result, rf'(?m)\bUSE {re.escape(left_name)}\s*$')

    def test_mesh_def_does_not_shadow_appearance(self):
        """An appearance USE must resolve to the closest preceding PBRAppearance DEF."""
        source = """
        <robot name="wheels">
          <material name="wheel_2"><color rgba="1 0 0 1"/></material>
          <link name="base">
            <visual><geometry><sphere radius="1"/></geometry><material name="wheel_2"/></visual>
            <visual><geometry><mesh filename="left/wheel.stl"/></geometry></visual>
            <visual><geometry><mesh filename="right/wheel.stl"/></geometry></visual>
            <visual><geometry><sphere radius="2"/></geometry><material name="wheel_2"/></visual>
          </link>
        </robot>
        """
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'wheels.proto'
            convertUrdfContent(source, output=str(output), relativePathPrefix=directory)
            result = output.read_text()
        definitions = {}
        appearance_types = []
        for name, node_type, reference in re.findall(r'\bDEF (\S+) (\w+) \{|\bappearance USE (\S+)', result):
            if name:
                definitions[name] = node_type
            else:
                appearance_types.append(definitions[reference])
        self.assertEqual(appearance_types, ['PBRAppearance'])
        self.assertIn('url "right/wheel.stl"', result)

    def test_mirrored_mesh(self):
        """Only instances with matching winding share a mesh."""
        source = """
        <robot name="wheels">
          <link name="base">
            <visual><geometry><mesh filename="wheel.stl"/></geometry></visual>
            <visual><geometry><mesh filename="wheel.stl" scale="1 -1 1"/></geometry></visual>
            <visual><geometry><mesh filename="wheel.stl" scale="1 -1 1"/></geometry></visual>
          </link>
        </robot>
        """
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'wheels.proto'
            convertUrdfContent(source, output=str(output), relativePathPrefix=directory)
            result = output.read_text()
        self.assertEqual(re.findall(r'geometry DEF (\S+) Mesh', result), ['wheel', 'wheel_cw'])
        self.assertRegex(result, r'DEF wheel_cw Mesh \{[^}]*ccw FALSE')
        self.assertEqual(result.count('geometry USE wheel_cw'), 1)

    def test_mesh_def_keeps_requested_link_and_joint_names(self):
        """Mesh aliases do not reuse explicit solid or joint DEF names."""
        source = """
        <robot name="wheels">
          <link name="base">
            <visual><geometry><mesh filename="left/wheel.stl"/></geometry></visual>
            <visual><geometry><mesh filename="right/wheel.stl"/></geometry></visual>
            <collision><geometry><mesh filename="right/wheel.stl"/></geometry></collision>
          </link>
          <link name="wheel"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
          <joint name="wheel_mesh_2" type="continuous"><parent link="base"/><child link="wheel"/></joint>
        </robot>
        """
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'wheels.proto'
            convertUrdfContent(source, output=str(output), relativePathPrefix=directory, linkToDef=True, jointToDef=True)
            result = output.read_text()
        self.assertEqual(re.findall(r'\bDEF wheel (\w+)', result), ['Solid'])
        self.assertEqual(re.findall(r'\bDEF wheel_mesh_2 (\w+)', result), ['HingeJoint'])
        right_name = re.search(r'\bDEF (\S+) Mesh \{\s+url "right/wheel.stl"', result).group(1)
        self.assertIn('DEF wheel_mesh Mesh', result)
        self.assertEqual(right_name, 'wheel_mesh_3')
        self.assertIn(f'boundingObject USE {right_name}', result)
