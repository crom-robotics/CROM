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

// A link with the marks of the terminal, drawn by React Flow's own BaseEdge.

import { cleanup, render } from '@testing-library/react';
import { Position } from '@xyflow/react';
import { afterEach, beforeAll, describe, expect, it } from 'vitest';
import { FlowEdge } from '../graph/FlowEdge';
import { marks } from '../graph/model';
import { link } from './fixtures';

// jsdom does not lay out SVG: the label of an edge measures itself with getBBox.
beforeAll(() => {
  (SVGElement.prototype as unknown as { getBBox: () => DOMRect }).getBBox = () => ({ x: 0, y: 0, width: 80, height: 14 }) as DOMRect;
});
afterEach(cleanup);

const at = { sourceX: 0, sourceY: 0, targetX: 300, targetY: 0, sourcePosition: Position.Right, targetPosition: Position.Left };

function draw(data: Parameters<typeof FlowEdge>[0]['data']) {
  const props = { id: 'e', source: 'a', target: 'b', ...at, data, label: '/chatter · 10 Hz', markerEnd: 'url(#m)' } as Parameters<typeof FlowEdge>[0];
  return render(
    <svg>
      <FlowEdge {...props} />
    </svg>,
  );
}

describe('a link of the map', () => {
  it('runs its marks along its path: out at the pace of the rate, answers back', () => {
    const { container } = draw({ link: null, marks: marks(link('/goto', 'a', 'b', { kind: 'action', rate: 9, back_rate: 99 })) });
    expect(container.querySelector('path.react-flow__edge-path')).toBeTruthy();
    const glyphs = [...container.querySelectorAll('text.mark')];
    expect(glyphs.map((t) => [t.textContent, t.getAttribute('class')])).toEqual([
      ['>', 'mark'],
      ['<', 'mark back'],
    ]);
    const motion = [...container.querySelectorAll('animateMotion')];
    // 300 px, 15 % longer as a curve, at 12 and 18 cells per second of 10 px.
    expect(motion.map((m) => [m.getAttribute('dur'), m.getAttribute('keyPoints')])).toEqual([
      ['2.88s', '0;1'],
      ['1.92s', '1;0'],
    ]);
    expect(motion[0]!.getAttribute('path')).toBe(container.querySelector('path.react-flow__edge-path')!.getAttribute('d'));
  });

  it('nothing runs where nothing flows, or with no data', () => {
    expect(draw({ link: null, marks: [] }).container.querySelectorAll('text.mark')).toHaveLength(0);
    cleanup();
    expect(draw(undefined).container.querySelectorAll('text.mark')).toHaveLength(0);
  });
});
