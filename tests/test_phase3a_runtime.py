import pytest
from experiments.phase3a.runtime import check_storage, verify_axes

def test_storage():
    with pytest.raises(RuntimeError):
        check_storage(16 * 1024**3, 60)
    check_storage(24 * 1024**3, 60)

def test_axes():
    assert verify_axes([(42.6,-5.57),(42.6,-5.56998781657069),(42.6000090009319,-5.57)]) < .003
    with pytest.raises(ValueError):
        verify_axes([(42.6,-5.57),(42.6,-5.570012),(42.599991,-5.57)])
