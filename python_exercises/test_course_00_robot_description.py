import unittest
from course_00_robot_description import SAMPLE_SRDF, SAMPLE_URDF, validate_robot_description, validate_urdf_text


class TestURDF(unittest.TestCase):
    def test_valid_urdf(self):
        self.assertTrue(validate_urdf_text(SAMPLE_URDF).valid)

    def test_invalid_xml(self):
        self.assertFalse(validate_urdf_text("<robot>").valid)

    def test_unknown_parent(self):
        bad = SAMPLE_URDF.replace('link="base_link"', 'link="missing"', 1)
        self.assertFalse(validate_urdf_text(bad).valid)

    def test_zero_axis(self):
        bad = SAMPLE_URDF.replace('xyz="0 1 0"', 'xyz="0 0 0"')
        self.assertFalse(validate_urdf_text(bad).valid)

    def test_reversed_limits(self):
        bad = SAMPLE_URDF.replace('lower="-2.5" upper="2.5"', 'lower="2.5" upper="-2.5"')
        self.assertFalse(validate_urdf_text(bad).valid)

    def test_nonpositive_mass(self):
        bad = SAMPLE_URDF.replace('value="2.0"', 'value="0.0"')
        self.assertFalse(validate_urdf_text(bad).valid)

    def test_invalid_inertia(self):
        bad = SAMPLE_URDF.replace('ixx="0.02"', 'ixx="-0.02"')
        self.assertFalse(validate_urdf_text(bad).valid)

    def test_orphan_link(self):
        bad = SAMPLE_URDF.replace('</robot>', '<link name="orphan"/></robot>')
        self.assertFalse(validate_urdf_text(bad).valid)

    def test_missing_inertial_warns(self):
        bad = SAMPLE_URDF.replace('  <inertial><mass value="2.0"/>\n    <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.01"/>\n  </inertial>\n', '')
        self.assertTrue(validate_urdf_text(bad).valid)
        self.assertTrue(validate_urdf_text(bad).warnings)


class TestSRDF(unittest.TestCase):
    def test_valid_srdf(self):
        result = validate_robot_description(SAMPLE_URDF, SAMPLE_SRDF)
        self.assertTrue(result["urdf"].valid)
        self.assertTrue(result["srdf"].valid)

    def test_unknown_chain_link(self):
        bad = SAMPLE_SRDF.replace('tip_link="arm_link"', 'tip_link="missing"')
        self.assertFalse(validate_robot_description(SAMPLE_URDF, bad)["srdf"].valid)

    def test_unknown_end_effector_group(self):
        bad = SAMPLE_SRDF.replace('group="arm"', 'group="missing"', 1)
        self.assertFalse(validate_robot_description(SAMPLE_URDF, bad)["srdf"].valid)


if __name__ == "__main__":
    unittest.main()
