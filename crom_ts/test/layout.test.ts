// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The structs this package hands to libcrom_c are laid out as the header says (D-118): the
// layout a C compiler made of crom.h, kept under the version of the interface.

import { test } from 'node:test';
import assert = require('node:assert/strict');
import { existsSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import { LAYOUT } from '@crom/node';

const koffi = require('koffi') as typeof import('koffi');

function kept(): string {
  const prefixes = (process.env['AMENT_PREFIX_PATH'] ?? '').split(':').filter((p) => p !== '');
  for (const prefix of prefixes) {
    const path = join(prefix, 'share', 'crom', 'test', 'abi_layout.txt');
    if (existsSync(path)) return path;
  }
  throw new Error('abi_layout.txt not found in AMENT_PREFIX_PATH');
}

test('the structs of TypeScript are laid out as the header says', () => {
  const lines = readFileSync(kept(), 'utf8').split('\n').filter((l) => l !== '' && !l.startsWith('abi '));
  for (const [name, type] of Object.entries(LAYOUT)) {
    const size = lines.find((l) => l.startsWith(`${name} `));
    if (!size) throw new Error(`${name} is not in the header`);
    const [, bytes, align] = size.split(' ');
    assert.equal(koffi.sizeof(type as never), Number(bytes), `${name}: size`);
    assert.equal(koffi.alignof(type as never), Number(align), `${name}: alignment`);
    const fields = lines.filter((l) => l.startsWith(`${name}.`));
    const members = koffi.introspect(type as never) as unknown as { members: Record<string, { offset: number }> };
    assert.deepEqual(
      Object.keys(members.members),
      fields.map((l) => l.split(' ')[0]!.slice(name.length + 1)),
      `${name}: its fields`,
    );
    for (const l of fields) {
      const [full, offset] = l.split(' ');
      const field = full!.slice(name.length + 1);
      assert.equal(members.members[field]!.offset, Number(offset), `${name}.${field}: offset`);
    }
  }
});
