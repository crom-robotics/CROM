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

// `crom manager`: `crom-manager`, run by `crom` as one of its extensions (D-107).

import * as fs from 'node:fs';
import * as os from 'node:os';
import * as path from 'node:path';
import { HELP, parse, Request } from './args';
import { start, status, stop } from './control';
import { Manager } from './server';
import { stateDir } from './state';

function isFile(file: string): boolean {
  try {
    return fs.statSync(file).isFile();
  } catch {
    return false;
  }
}

/** The pages, installed beside the server. */
export const WEB_ROOT = path.join(__dirname, '..', 'web');

// The server itself, in the foreground until SIGTERM or SIGINT.
async function serve(request: Extract<Request, { kind: 'serve' }>): Promise<number> {
  // Whatever it changes, the audit says it was asked through Crom Manager, by whom (D-140).
  process.env['CROM_ACTOR'] = `crom-manager:${os.userInfo().username}`;
  const manager = new Manager({ ...request, dir: stateDir(), webRoot: WEB_ROOT });
  const state = await manager.start();
  console.log(`crom manager: listening at ${state.url} (pid ${state.pid})`);
  await new Promise<void>((resolve) => {
    const leave = () => {
      process.off('SIGTERM', leave);
      process.off('SIGINT', leave);
      void manager.close().then(resolve);
    };
    process.on('SIGTERM', leave);
    process.on('SIGINT', leave);
  });
  return 0;
}

/** Where a command writes: the terminal, or what a test gives. */
export interface Output {
  write(text: string): unknown;
}

export async function main(args: string[], out: Output = process.stdout, err: Output = process.stderr): Promise<number> {
  let request: Request;
  try {
    request = parse(args);
  } catch (e) {
    err.write(`crom manager: ${(e as Error).message}\n`);
    return 2;
  }
  try {
    if (request.kind === 'help') {
      out.write(HELP);
      return 0;
    }
    if (request.kind === 'serve') return await serve(request);
    const dir = stateDir();
    if (request.kind === 'start' && request.system && !isFile(request.system)) {
      err.write(`crom manager: --system ${request.system}: no such file\n`);
      return 2;
    }
    const outcome =
      request.kind === 'start'
        ? await start(dir, request, __filename)
        : request.kind === 'stop'
          ? await stop(dir, request.timeoutMs)
          : await status(dir, request.json);
    (outcome.code === 0 ? out : err).write(outcome.text);
    return outcome.code;
  } catch (e) {
    err.write(`crom manager: ${(e as Error).message}\n`);
    return 1;
  }
}

if (require.main === module) {
  void main(process.argv.slice(2)).then((code) => {
    process.exitCode = code;
  });
}
