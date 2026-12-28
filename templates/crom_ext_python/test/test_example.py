# Copyright 2026 Intelligent Robotics Lab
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


"""The test of ``crom example``, in a domain of its own (``crom.testing``)."""

import pathlib
import subprocess
import sys

from crom import testing

PROGRAM = str(pathlib.Path(__file__).resolve().parent.parent / 'crom_example.py')

# A component that writes a topic, run in the domain of the test.
COMPONENT = '''
import time, crom
crom.init()
c = crom.Component('somebody')
out = c.connect_out(crom.message('std_msgs/msg/String'), '/news')
while crom.ok():
    time.sleep(0.05)
'''


def says(domain):
    done = subprocess.run([sys.executable, PROGRAM], env=domain.env, capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stderr
    return done.stdout


def test_it_counts_what_the_domain_has():
    with testing.Domain() as domain:
        assert says(domain) == '0 components, 0 topics\n'
        domain.run(sys.executable, '-c', COMPONENT)
        # Its /news and its /rosout, as any node of ROS 2 has (D-179).
        testing.wait_until(lambda: says(domain) == '1 components, 2 topics\n', 'the component to be counted')


def test_it_says_what_it_is():
    done = subprocess.run([sys.executable, PROGRAM, '--help'], capture_output=True, text=True, timeout=30)
    assert done.stdout.startswith('How many components and topics')
