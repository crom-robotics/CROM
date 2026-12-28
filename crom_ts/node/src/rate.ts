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

// A drift-free rate for a program with a loop of its own: the library's (crom_rate_*); its
// sleep waits away from the thread of Node (D-120).

import { CromError, Status } from '@crom/types';
import { check, lib } from './lib.ts';

const rateCreateHz = lib.func('int crom_rate_create_hz(double, _Out_ void **)');
const rateCreate = lib.func('int crom_rate_create(int64_t, _Out_ void **)');
const rateSleep = lib.func('int crom_rate_sleep(void *)');
const rateMissed = lib.func('uint64_t crom_rate_missed(void *)');
const ratePeriodNs = lib.func('int64_t crom_rate_period_ns(void *)');
const rateDestroy = lib.func('void crom_rate_destroy(void *)');

const forgotten = new FinalizationRegistry((handle: unknown) => rateDestroy(handle));

/** Keeps a period without drift: sleep() resolves at the next tick, not after "what is
 * left". If ticks already passed it does not sleep, counts them as missed and goes on from
 * now. `new Rate(10)` is 10 Hz; `new Rate({ period: 0.1 })` the same by its period.
 *
 *     const rate = new Rate(10);
 *     while (ok()) { work(); await rate.sleep(); }
 */
export class Rate {
  /** @internal */ handle: unknown;
  private sleeping = false;

  /** Creates a rate with its first tick one period from now.
   * @param rate - A positive finite frequency in hertz, or an object whose `period` is
   * a positive interval in seconds.
   * @throws {@link CromError} with `Status.Argument` if the settings are invalid.
   */
  constructor(rate: number | { period: number }) {
    const out: unknown[] = [null];
    if (typeof rate === 'number') {
      check(rateCreateHz(rate, out));
    } else if (typeof rate === 'object' && rate !== null && typeof rate.period === 'number') {
      const ns = rate.period * 1e9;
      // A period the core refuses either way: not a whole number of nanoseconds it can hold.
      if (!Number.isFinite(ns) || ns >= 2 ** 63) {
        throw new CromError(Status.Argument, `period: ${String(rate.period)} is not a number of seconds a rate keeps`);
      }
      check(rateCreate(BigInt(Math.round(ns)), out));
    } else {
      throw new CromError(Status.Argument, 'a rate takes hertz, or { period } in seconds');
    }
    this.handle = out[0];
    forgotten.register(this, this.handle, this);
  }

  /** Seconds between two ticks. */
  get period(): number {
    return Number(ratePeriodNs(this.open())) / 1e9;
  }

  /** Total ticks missed since creation, initially zero. */
  get missed(): number {
    return Number(rateMissed(this.open()));
  }

  /** Resolves at the next tick, away from the thread of Node; ticks already passed are
   * counted as missed. One sleep at a time. */
  sleep(): Promise<void> {
    let handle: unknown;
    try {
      handle = this.open();
      if (this.sleeping) throw new CromError(Status.WouldBlock, 'the rate is already sleeping');
    } catch (e) {
      return Promise.reject(e);
    }
    this.sleeping = true;
    return new Promise((resolve, reject) => {
      rateSleep.async(handle, (error: unknown, code: number) => {
        this.sleeping = false;
        if (error) return reject(error);
        try {
          check(code);
          resolve();
        } catch (e) {
          reject(e);
        }
      });
    });
  }

  /** Lets go of it. Refused while it sleeps. */
  close(): void {
    if (this.sleeping) throw new CromError(Status.WouldBlock, 'the rate is sleeping');
    if (this.handle) {
      forgotten.unregister(this);
      rateDestroy(this.handle);
    }
    this.handle = null;
  }

  private open(): unknown {
    if (!this.handle) throw new CromError(Status.Closed, 'the rate is closed');
    return this.handle;
  }
}
