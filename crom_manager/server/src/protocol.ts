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

import type { GraphAnswer, PsAnswer, TopAnswer, UsageAnswer } from '@crom/types';

export type {
  CycleStatus,
  GraphAnswer,
  MapBox,
  MapLink,
  PsAnswer,
  PsNode,
  SilentMachine,
  TopAnswer,
  TopTopic,
  UsageAnswer,
  UsageCore,
  UsageCycle,
  UsageMachine,
  UsageProcess,
} from '@crom/types';
export type {
  AuditAnswer,
  AuditEntry,
  BlackboxAnswer,
  BlackboxEvent,
  BlackboxIncidentsAnswer,
  BlackboxShowAnswer,
  LifecycleListAnswer,
  ModeAnswer,
  ModeEvent,
  ModeStatus,
  ModeTable,
  ParamDescribeAnswer,
  ParamDescribed,
  TraceSpan,
  TraceSpansAnswer,
  TraceStatsAnswer,
  DeployEventAnswer,
  DeployMachine,
  DeployStatusAnswer,
  DeployTargetsAnswer,
  DoctorAnswer,
} from '@crom/types';

/** GET /api/v1/manager, and the first event of /api/v1/events. */
export interface ManagerInfo {
  version: 1;
  manager: string;
  instance: string;
  pid: number;
  started_ms: number;
  node: string;
  /** The CROM domain it looks at (ROS_DOMAIN_ID): chosen in the pages. */
  domain: number;
  /** CROM_SHM_DIR, when it fixes where the domain is (then it cannot be changed here). */
  fixed_dir: string | null;
  /** The system file it deploys (`--system`), or none. */
  system: string | null;
}

/** The header every change (POST) carries: the identity the page confirmed (D-169). */
export const IDENTITY_HEADER = 'x-crom-identity';

/** Who a Crom Manager is and which domain it looks at, as one text: a server started again, or
 * another domain, is another identity, and a change sent for the one before is refused. */
export const identityOf = (info: ManagerInfo): string => `${info.instance} ${info.pid} ${info.started_ms} domain ${info.domain}`;

/** POST /api/v1/domain: look at another domain of this machine. */
export interface DomainRequest {
  domain: number;
}

/** The commands the system is looked at with. */
export type Command = 'ps' | 'top' | 'graph' | 'graph-all' | 'usage';

/** What a command answers. */
export type Answer = PsAnswer | TopAnswer | GraphAnswer | UsageAnswer;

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
  /** The map with the topics and services every node has, while a page asks for it. */
  'graph-all': Sample | null;
  /** What each machine, process and cycle costs (D-154), while a page shows the Dashboard. */
  usage: Sample | null;
}

/** Every refusal or failure of the API, with its HTTP status. */
export interface ErrorAnswer {
  version: 1;
  error: string;
}

/** A port of a component that can be rewired: `kind` is in, out, server, client,
 * action_server or action_client; `declared` names it in a rule. */
export interface RemotePort {
  kind: string;
  declared: string;
  current: string;
  rosType: string;
}

/** A component that can be rewired; `machine:/node` names it from another machine. */
export interface RemoteComponent {
  node: string;
  pid: number;
  machine: string;
  ports: RemotePort[];
}

/** What a rule did, or would do. */
export interface RemoteChange {
  kind: string;
  port: string;
  before: string;
  now: string;
}

/** GET /api/v1/ports. */
export interface PortsAnswer {
  version: 1;
  components: RemoteComponent[];
}

/** POST /api/v1/remap/check and /apply: `node` as `machine:/node` or `/node`. */
export interface RemapRequest {
  node: string;
  rules: Record<string, string>;
  /** Inputs switch only once the new topic has data, within this. */
  when_ready_s?: number;
  timeout_s?: number;
}

/** POST /api/v1/remap/reset. */
export interface ResetRequest {
  node: string;
  timeout_s?: number;
}

/** What was done (`done`), or would be done (a check). */
export interface RemapResult {
  version: 1;
  node: string;
  done: boolean;
  rules: RemoteChange[];
}

/** The transitions of the life cycle a page may ask for. */
export type TransitionName = 'configure' | 'activate' | 'deactivate' | 'cleanup' | 'shutdown';

/** POST /api/v1/lifecycle/transition. */
export interface TransitionRequest {
  node: string;
  transition: TransitionName;
}

/** POST /api/v1/params/set: each value as written, with the type `param describe` gave. */
export interface ParamsRequest {
  node: string;
  values: Record<string, { type: string; value: string }>;
}

/** POST /api/v1/mode/set: the mode, and why (it goes into the log of the modes). */
export interface ModeChangeRequest {
  mode: string;
  reason: string;
}

/** What a change of the life cycle, the parameters or the mode did: done, or an error. */
export interface DoneAnswer {
  version: 1;
  done: true;
}

/** What a deploy job does to its machines: a deploy, or going back a release. */
export type DeployKind = 'deploy' | 'rollback';

/** A machine of a deploy job, as it goes. */
export interface DeployTargetState {
  name: string;
  /** pending; running; done (a `done`, exit code 0, in time); failed (said, or a non-zero exit
   * without saying); contradicted (what it said and how it ended disagree); timed_out (stopped
   * at its deadline); skipped (a machine before it did not end done). */
  state: 'pending' | 'running' | 'done' | 'failed' | 'contradicted' | 'timed_out' | 'skipped';
  /** The step it is in, while running. */
  step: string | null;
  /** Its number, of `total` steps. */
  n: number | null;
  total: number | null;
  /** When the step began (the server's clock). */
  step_started_ms: number | null;
  /** How far the step is, if crom deploy says (at most once a second); null between. */
  progress: DeployProgress | null;
  /** The release that runs there once done. */
  release: number | null;
  /** What runs there, read back when it did not end done; null until read. */
  found: DeployFound | null;
  why: string | null;
  /** The last lines it said. */
  lines: string[];
}

/** What runs on a machine, read back (`crom deploy status`) after a deploy that did not end
 * done: its release and state, or why it could not be read (then it is not known). */
export interface DeployFound {
  release: number | null;
  active: string | null;
  error: string | null;
  read_ms: number;
}

/** How far a long step is: `done` of `total` (null when not known) `unit`, on `what`. Within
 * one step the unit may change and the count start again: another phase of it. */
export interface DeployProgress {
  done: number;
  total: number | null;
  unit: 'packages' | 'bytes' | 'processes';
  what: string | null;
  /** Seconds since the tool below said something, when told. */
  quiet_s: number;
  /** Seconds since the step began, as crom deploy counts them, when told; null if not said. */
  seconds: number | null;
  /** When it was told (the server's clock). */
  at_ms: number;
}

/** GET /api/v1/deploy/job, and the event `deploy`: the deploy of the console, running or ended. */
export interface DeployJob {
  version: 1;
  id: number;
  kind: DeployKind;
  system: string;
  started_ms: number;
  running: boolean;
  targets: DeployTargetState[];
}

/** GET /api/v1/deploy: the system file given at start, and its machines. */
export interface DeploySystemAnswer {
  version: 1;
  file: string;
  targets: import('@crom/types').DeployTargetsAnswer;
}
