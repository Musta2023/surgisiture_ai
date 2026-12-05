import surgisuture_vision
from surgisuture_interfaces.msg import SuturingPointPair


def test_package_import_and_interfaces():
    assert surgisuture_vision.__version__ == '0.1.0'
    pair = SuturingPointPair()
    assert pair.operator_approved is False
