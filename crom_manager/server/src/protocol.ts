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

// What the server and its pages say to each other (version 1): only types, shared by both.

import type { GraphAnswer, PsAnswer, TopAnswer } from '@crom/types';

export type { CycleStatus, GraphAnswer, MapBox, MapLink, PsAnswer, PsNode, SilentMachine, TopAnswer, TopTopic } from '@crom/types';

/** GET /api/v1/manager, and the first event of /api/v1/events. */
export interface ManagerInfo {
  version: 1;
  manager: string;
  instance: string;
  pid: number;
  started_ms: number;
  node: string;
  domain: string | null;
}

/** The commands the system is looked at with. */
export type Command = 'ps' | 'top' | 'graph';

/** What a command answers. */
export type Answer = PsAnswer | TopAnswer | GraphAnswer;

/** One look of a command (event `sample`): its answer, or why there is none. */
export interface Sample {
  version: 1;
  command: Command;
  /** Wall-clock time of the answer, in ms. */
  taken_ms: number;
  answer: Answer | null;
  error: string | null;
}

/** GET /api/v1/system: the last looks, and whether the system is being looked at. */
export interface SystemAnswer {
  version: 1;
  watching: boolean;
  ps: Sample | null;
  top: Sample | null;
  graph: Sample | null;
}

/** Every refusal or failure of the API, with its HTTP status. */
export interface ErrorAnswer {
  version: 1;
  error: string;
}
