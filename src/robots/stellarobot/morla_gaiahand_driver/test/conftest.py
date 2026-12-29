from pathlib import Path

import pytest

from morla_core.composition import compile_system, load_document

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture(scope='session')
def dual():
    return compile_system(load_document(CONFIG / 'assembly.dual.fake.yaml'))
