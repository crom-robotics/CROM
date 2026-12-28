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

// Message types, from the definitions installed, as the core describes them: no generation
// step, as in Python. The codec itself is @crom/types, which a browser can use too.

import { Codec, codecs, type ConstantsOf, type MessageOf, type TypeDescription } from '@crom/types';
import { check, lib, taken, text } from './lib.ts';

const describeType = lib.func('int crom_describe_type(const char *, _Out_ void **)');
const definitionOf = lib.func('int crom_type_definition(const char *, _Out_ void **)');
const typesInstalled = lib.func('int crom_types_installed(_Out_ void **)');
const known = new Map<string, Codec>();

/** What is installed: whole interfaces, and the types a topic can carry, each sorted. */
export interface InstalledTypes {
  /** Version of the installed-types response format. */
  version: number;
  /** Packages that own the installed interfaces. */
  interfaces: string[];
  /** Installed ROS type names. */
  types: string[];
}

/** The text of an installed message type and of the types it contains, as ROS 2 bags keep it. */
export function typeDefinition(rosType: string): string {
  const out: unknown[] = [null];
  check(definitionOf(text(rosType, 'the type'), out));
  return taken(out[0]);
}

/** What is installed in the environment. */
export function installedTypes(): InstalledTypes {
  const out: unknown[] = [null];
  check(typesInstalled(out));
  return JSON.parse(taken(out[0])) as InstalledTypes;
}

/** The description of an installed type, as JSON text (what a browser is sent). */
export function describe(rosType: string): TypeDescription {
  const out: unknown[] = [null];
  check(describeType(text(rosType, 'the type'), out));
  return JSON.parse(taken(out[0])) as TypeDescription;
}

/** The codec of an installed type, `package/msg/Name`: one per type. Typed if the type
 * was generated (`crom generate ts`). */
export function message<K extends string>(rosType: K): Codec<MessageOf<K>, ConstantsOf<K>> {
  const ready = known.get(rosType);
  if (ready && ready.hash) return ready as unknown as Codec<MessageOf<K>, ConstantsOf<K>>;
  return codecs(describe(rosType), known) as unknown as Codec<MessageOf<K>, ConstantsOf<K>>;
}
