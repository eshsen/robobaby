from ament_copyright.main import main
import pytest


# Remove the skip once the source files have a copyright header.
@pytest.mark.skip(
    reason='No copyright header has been placed in the source files.',
)
@pytest.mark.copyright
@pytest.mark.linter
def test_copyright():
    rc = main(argv=['.', 'test'])
    assert rc == 0, 'Found errors'
