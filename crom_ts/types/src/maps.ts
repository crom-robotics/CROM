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

// The static types of messages, services and actions, by their ROS 2 names. Empty here:
// `crom generate ts` widens them (crom-types.d.ts). A name not generated is a Message.

import type { Message } from './cdr.ts';

/** Message types: `'pkg/msg/Name': { field: type; ... }`. */
export interface Messages {}

/** The constants of each message type, as literal types. */
export interface MessageConstants {}

/** Service types: `'pkg/srv/Name': { request; response }`. */
export interface Services {}

/** Action types: `'pkg/action/Name': { goal; result; feedback }`. */
export interface Actions {}

/** What may be given for a `T`: any field left out takes its default, inside too. */
export type Draft<T> = T extends Uint8Array
  ? T
  : T extends (infer E)[]
    ? Draft<E>[]
    : T extends object
      ? { [K in keyof T]?: Draft<T[K]> }
      : T;

/** The message of a type name; a Message if it was not generated. */
export type MessageOf<K extends string> = K extends keyof Messages ? Messages[K] : Message;

/** The constants of a type name. */
export type ConstantsOf<K extends string> = K extends keyof MessageConstants
  ? MessageConstants[K]
  : Readonly<Record<string, unknown>>;

type Part<M, K, P extends string> = K extends keyof M ? (M[K] extends Record<P, infer T> ? T : Message) : Message;

/** The request of a service type. */
export type RequestOf<K extends string> = Part<Services, K, 'request'>;
/** The response of a service type. */
export type ResponseOf<K extends string> = Part<Services, K, 'response'>;
/** The goal of an action type. */
export type GoalOf<K extends string> = Part<Actions, K, 'goal'>;
/** The result of an action type. */
export type ResultOf<K extends string> = Part<Actions, K, 'result'>;
/** The feedback of an action type. */
export type FeedbackOf<K extends string> = Part<Actions, K, 'feedback'>;
