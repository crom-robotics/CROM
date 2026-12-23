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

// The frame of every page: the bar on top, the sections on the side, the page in the middle.

import type { Connection } from './api';
import { useManager } from './api';
import { Overview } from './Overview';
import type { Choice } from './theme';
import { useTheme } from './theme';

const CONNECTION: Record<Connection, string> = {
  connecting: 'Connecting',
  live: 'Live',
  lost: 'Not connected',
};

const THEME: Record<Choice, string> = {
  auto: 'Theme: as the system',
  light: 'Theme: light',
  dark: 'Theme: dark',
};

export function App() {
  const { choice, theme, cycle } = useTheme();
  const { connection, info } = useManager();
  return (
    <div className="shell">
      <header className="top">
        <img className="brand-icon" src={theme === 'dark' ? '/static/crom_icon_dark.png' : '/static/crom_icon.png'} alt="" />
        <span className="brand">Crom Manager</span>
        <span className={`connection ${connection}`} role="status" aria-live="polite">
          <span className="dot" aria-hidden="true" />
          {CONNECTION[connection]}
        </span>
        <button type="button" className="theme" onClick={cycle} title={THEME[choice]} aria-label={THEME[choice]}>
          {choice === 'auto' ? '◐' : choice === 'light' ? '☀' : '☾'}
        </button>
      </header>
      <nav className="side" aria-label="Sections">
        <a className="current" href="#overview" aria-current="page">
          Overview
        </a>
      </nav>
      <main className="page">
        <Overview connection={connection} info={info} />
      </main>
    </div>
  );
}
