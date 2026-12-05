import surgisuture_teleop
from surgisuture_interfaces.msg import JointFeedbackState


def test_package_import_and_interfaces():
    assert surgisuture_teleop.__version__ == '0.1.0'
    msg = JointFeedbackState()
    assert msg.has_follower_physical_feedback is False
