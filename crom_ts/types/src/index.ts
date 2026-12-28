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

// @crom/types: what CROM's data looks like, with nothing native: it runs in Node and in a
// browser alike.

export { CromError, Status } from './errors.ts';
export { Codec, codecs } from './cdr.ts';
export type { ConstantDescription, FieldDescription, Message, TypeDescription } from './cdr.ts';
export type {
  Actions,
  ConstantsOf,
  Draft,
  FeedbackOf,
  GoalOf,
  MessageConstants,
  MessageOf,
  Messages,
  RequestOf,
  ResponseOf,
  ResultOf,
  Services,
} from './maps.ts';
// What the commands of crom say with --json (generated from crom-cli: crom generate ts --answers).
export type * from './answers.ts';

/**
 * Converts a signed duration to milliseconds.
 * @param nanoseconds - Duration in nanoseconds, such as the difference between two clock readings.
 * @returns Signed milliseconds, including the fractional part.
 */
export function milliseconds(nanoseconds: bigint): number {
  return Number(nanoseconds) / 1e6;
}
