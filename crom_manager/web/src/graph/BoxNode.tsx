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

// A box of the map: its name, what crom graph says of it, its health in colour and in words.

import type { NodeProps } from '@xyflow/react';
import { Handle, Position } from '@xyflow/react';
import type { BoxData } from './model';
import { boxWidth, BOX_HEIGHT } from './model';

export const KIND: Record<string, string> = { component: 'CROM', ros2: 'ROS 2', crom: 'CROM, other machine', nobody: '' };

export const HEALTH: Record<string, string> = {
  ok: 'fine',
  idle: 'nothing moves',
  outside: 'seen, not measured',
  warn: 'to look at',
  bad: 'wrong',
};

export function BoxNode({ data }: NodeProps & { data: BoxData }) {
  const { box, dim } = data;
  return (
    <div
      className={`box ${box.kind} ${box.health}${dim ? ' dim' : ''}`}
      title={`${box.lines[0] ?? box.id}: ${HEALTH[box.health] ?? box.health}`}
      // Set by React through the DOM's style object, which the CSP allows (no inline text).
      style={{ width: boxWidth(box), height: BOX_HEIGHT }}
    >
      <Handle type="target" position={Position.Left} isConnectable={Boolean(data.rewire)} />
      <div className="box-name">{box.lines[0]}</div>
      <div className="box-line">
        {KIND[box.kind] && <span className="box-kind">{KIND[box.kind]}</span>}
        {box.lines.slice(1).join(' ')}
      </div>
      <Handle type="source" position={Position.Right} isConnectable={Boolean(data.rewire)} />
    </div>
  );
}
