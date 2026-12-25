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

// Topics: what crom top sees, on this machine and on the others.

import { useState } from 'react';
import type { Sample, TopTopic } from './live';
import { useEvidence } from './live';
import { Known, Source, staleClass } from './parts';
import { topOf } from './system';
import { bytes, hz, seconds } from './units';

function Table({ topics, local }: { topics: TopTopic[]; local: boolean }) {
  return (
    <div className="table-wrap">
      <table>
        <thead>
          <tr>
            <th>Topic</th>
            <th>Type</th>
            <th className="num" title="here + outside">Writers</th>
            <th className="num" title="here + outside">Readers</th>
            <th className="num">Rate</th>
            <th className="num">Age</th>
            <th className="num">Size</th>
            {local && <th className="num">Memory</th>}
            {local && <th className="num" title="messages the slowest reader is behind">Lag</th>}
          </tr>
        </thead>
        <tbody>
          {topics.map((t) => (
            <tr key={t.topic}>
              <td>{t.topic}</td>
              <td className="type">{t.type}</td>
              <td className="num">{t.writers}{t.outside_writers ? ` + ${t.outside_writers}` : ''}</td>
              <td className="num">{t.readers}{t.outside_readers ? ` + ${t.outside_readers}` : ''}</td>
              <td className="num"><Known value={t.hz} show={hz} /></td>
              <td className="num"><Known value={t.age_s} show={seconds} /></td>
              <td className="num"><Known value={t.size} show={bytes} /></td>
              {local && <td className="num">{bytes(t.memory)}</td>}
              {local && <td className="num"><Known value={t.lag} /></td>}
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  );
}

export function Topics({ sample }: { sample: Sample | null }) {
  const [text, setText] = useState('');
  const top = topOf(sample);
  const current = useEvidence(sample) === 'current';
  const t = text.trim().toLowerCase();
  const keep = (x: TopTopic) => !t || x.topic.toLowerCase().includes(t) || x.type.toLowerCase().includes(t);
  return (
    <section aria-labelledby="topics-title" className={staleClass(current)}>
      <h1 id="topics-title">Topics</h1>
      <p className="sources">
        <Source sample={sample} label="crom top" />
      </p>
      <div className="filters">
        <input type="search" placeholder="Filter by name or type" aria-label="Filter by name or type" value={text} onChange={(e) => setText(e.target.value)} />
      </div>
      {top === null ? (
        <p className="unknown">Not known yet.</p>
      ) : (
        <>
          <h2>This machine</h2>
          <Table topics={top.topics.filter(keep)} local />
          {top.machines.map((m) => (
            <div key={m.machine}>
              <h2>{m.machine}</h2>
              <Table topics={m.topics.filter(keep)} local={false} />
            </div>
          ))}
        </>
      )}
    </section>
  );
}
