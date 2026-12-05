import surgisuture_learning
from surgisuture_interfaces.msg import SafetyState


def test_package_import_and_interfaces():
    assert surgisuture_learning.__version__ == '0.1.0'
    state = SafetyState()
    assert state.mode == SafetyState.MODE_DISARMED
