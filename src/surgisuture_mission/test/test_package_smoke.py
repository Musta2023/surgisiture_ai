import surgisuture_mission
from surgisuture_interfaces.action import ExecuteSuturingStep


def test_package_import_and_interfaces():
    assert surgisuture_mission.__version__ == '0.1.0'
    goal = ExecuteSuturingStep.Goal()
    goal.require_operator_confirmation = True
    assert goal.require_operator_confirmation is True
