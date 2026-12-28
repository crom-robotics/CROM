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

/** What went wrong: the values of `crom_status_t`. */
export const Status = {
  Ok: 0,
  Argument: 1,
  Name: 2,
  Domain: 3,
  Type: 4,
  TypeMismatch: 5,
  TooLarge: 6,
  Message: 7,
  Shm: 8,
  Io: 9,
  Internal: 10,
  Unanswered: 11,
  WouldBlock: 12,
  Transform: 13,
  Closed: 14,
  Activity: 15,
  Mode: 16,
  Poisoned: 17,
  /** Answers of a client overwritten before it took them (D-171). */
  Lost: 18,
} as const;

export type Status = (typeof Status)[keyof typeof Status];

/** Every failure of CROM. `status` says what kind it is. */
export class CromError extends Error {
  /** Status code returned by CROM. */
  readonly status: Status;

  /** Constructs a CROM error from its status and diagnostic text. */
  constructor(status: Status, text: string) {
    super(text);
    this.name = 'CromError';
    this.status = status;
  }
}
