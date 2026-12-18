# Copyright 2015 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from ament_pep257.main import main
import pytest


# The docstring layout rules this package was never written to (its docstrings
# are prose that starts on the first line); the same list as in setup.cfg.
NOT_CHECKED = ['D200', 'D205', 'D209', 'D213', 'D400', 'D401', 'D402', 'D403', 'D415']


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257():
    rc = main(argv=['.', 'test', '--add-ignore', *NOT_CHECKED])
    assert rc == 0, 'Found code style errors / warnings'
