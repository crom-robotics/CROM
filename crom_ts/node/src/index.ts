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

// @crom/node: CROM for programs of Node, through libcrom_c.

export { CromError, milliseconds, Status } from '@crom/types';
export type {
  Actions,
  ConstantsOf,
  Draft,
  FeedbackOf,
  GoalOf,
  Message,
  MessageConstants,
  MessageOf,
  Messages,
  RequestOf,
  ResponseOf,
  ResultOf,
  Services,
} from '@crom/types';
export { ABI_MAJOR, ABI_MINOR } from './lib.ts';
export { describe, installedTypes, message, typeDefinition } from './messages.ts';
export type { InstalledTypes } from './messages.ts';
export { Activity, Component, Cycle, debug, error, fatal, In, info, log, Out, LAYOUT, now, run, Trigger, warn } from './component.ts';
export type {
  ActivityOptions,
  AnyIn,
  AnyOut,
  ScheduleOptions,
  ActivityReport,
  LogLevel,
  Options,
  Miss,
  RunComponentsOptions,
  RunOptions,
  RunReport,
  SampleInfo,
  State,
  Step,
  Transition,
} from './component.ts';
export { Client, Server, serviceTimeout } from './service.ts';
export type { Request } from './service.ts';
export { ActionClient, ActionServer, actionTimeout, GoalsServer } from './action.ts';
export type { GoalState, GoalStatus, Outcome, ServeActionOptions } from './action.ts';
export { Rate } from './rate.ts';
export { Param, PARAM_TYPES } from './param.ts';
export type { ParamOptions, ParamType, ParamValue } from './param.ts';
export { Tf, TfBroadcaster, Transform } from './tf.ts';
export type { StampedTransform, Velocity, VelocityOptions } from './tf.ts';
export * as remote from './remote.ts';
export * as clock from './clock.ts';
export { clearShutdown, init, ok, shutdown, why } from './lifetime.ts';
export type { Why } from './lifetime.ts';
export type { RemoteChange, RemoteComponent, RemotePort } from './remote.ts';
export { ModeRequest, Modes, systemModes } from './modes.ts';
export type { ModeEvent, ModeOutcome, ModeStatus } from './modes.ts';
export {
  AskedRequest,
  AsyncSystemWatch,
  Manager,
  systemManager,
  SystemWatch,
  systemView,
  systemViewAsync,
  systemWatch,
  systemWatchAsync,
  TopicWatch,
} from './observe.ts';
export { stopWorker } from './pool.ts';
export type { AskedOutcome, ComponentView, CycleView, SystemAnswers, TopicView } from './observe.ts';
