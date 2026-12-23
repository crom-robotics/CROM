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

// Light and dark: the system's by default, or the one chosen (kept in the browser).

import { useEffect, useState } from 'react';

export type Choice = 'auto' | 'light' | 'dark';
export type Theme = 'light' | 'dark';

/** The key of the choice; public/theme.js reads it before the first paint. */
export const KEY = 'crom-manager-theme';
const QUERY = '(prefers-color-scheme: dark)';

export function readChoice(storage: Pick<Storage, 'getItem'> | null): Choice {
  try {
    const c = storage?.getItem(KEY);
    return c === 'light' || c === 'dark' ? c : 'auto';
  } catch {
    return 'auto';
  }
}

export function saveChoice(storage: Pick<Storage, 'setItem' | 'removeItem'> | null, choice: Choice): void {
  try {
    if (choice === 'auto') storage?.removeItem(KEY);
    else storage?.setItem(KEY, choice);
  } catch {
    // Storage off: the choice lasts while the page is open.
  }
}

export const resolve = (choice: Choice, systemDark: boolean): Theme =>
  choice === 'auto' ? (systemDark ? 'dark' : 'light') : choice;

/** auto → light → dark → auto. */
export const next = (choice: Choice): Choice => (choice === 'auto' ? 'light' : choice === 'light' ? 'dark' : 'auto');

function storage(): Storage | null {
  try {
    return window.localStorage;
  } catch {
    return null;
  }
}

/** The choice and the theme it gives, kept on <html data-theme> and following the system. */
export function useTheme(): { choice: Choice; theme: Theme; cycle: () => void } {
  const media = window.matchMedia(QUERY);
  const [choice, setChoice] = useState<Choice>(() => readChoice(storage()));
  const [systemDark, setSystemDark] = useState(media.matches);
  useEffect(() => {
    const changed = (e: MediaQueryListEvent) => setSystemDark(e.matches);
    media.addEventListener('change', changed);
    return () => media.removeEventListener('change', changed);
  }, [media]);
  const theme = resolve(choice, systemDark);
  useEffect(() => {
    document.documentElement.dataset['theme'] = theme;
  }, [theme]);
  const cycle = () => {
    const c = next(choice);
    saveChoice(storage(), c);
    setChoice(c);
  };
  return { choice, theme, cycle };
}
