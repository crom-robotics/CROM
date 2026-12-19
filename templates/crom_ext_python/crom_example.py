#!/usr/bin/env python3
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

"""``crom example``: how many components and topics the domain has.

A command of your own for ``crom`` (``docs/extending.md``): it looks at the domain through the
public API, without being a component, and says what it sees.
"""

import sys

import crom


def main():
    if '--help' in sys.argv[1:]:
        print('How many components and topics the domain has (an example of an extension)')
        return 0
    nodes = [n for n in crom.system_view('ps')['nodes'] if n['alive']]
    topics = crom.system_view('topic list')['topics']
    print(f'{len(nodes)} components, {len(topics)} topics')
    return 0


if __name__ == '__main__':
    crom.init()
    sys.exit(main())
