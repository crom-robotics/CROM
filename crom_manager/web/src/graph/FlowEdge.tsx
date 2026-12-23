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

// A link of the map: its line and label, and marks running along it while something flows,
// at the pace of the terminal (an SVG animation along the path: nothing inline in the page).

import type { Edge, EdgeProps } from '@xyflow/react';
import { BaseEdge, getBezierPath } from '@xyflow/react';
import type { LinkData } from './model';

/** Pixels a cell of the terminal stands for. */
export const CELL_PX = 10;

/** Seconds a mark takes from one end to the other of a link this long, at this speed. */
export const crossing = (length: number, speed: number) => Math.max(0.2, length / (speed * CELL_PX));

export function FlowEdge(props: EdgeProps<Edge<LinkData>>) {
  const [path, labelX, labelY] = getBezierPath({
    sourceX: props.sourceX,
    sourceY: props.sourceY,
    sourcePosition: props.sourcePosition,
    targetX: props.targetX,
    targetY: props.targetY,
    targetPosition: props.targetPosition,
  });
  // A curve is a little longer than the straight line between its ends.
  const length = 1.15 * Math.hypot(props.targetX - props.sourceX, props.targetY - props.sourceY);
  return (
    <>
      <BaseEdge path={path} markerEnd={props.markerEnd} label={props.label} labelX={labelX} labelY={labelY} interactionWidth={20} />
      {(props.data?.marks ?? []).map((m) => (
        <text key={m.glyph} className={`mark${m.back ? ' back' : ''}`} textAnchor="middle" dominantBaseline="central">
          {m.glyph}
          <animateMotion
            dur={`${crossing(length, m.speed).toFixed(2)}s`}
            repeatCount="indefinite"
            path={path}
            keyPoints={m.back ? '1;0' : '0;1'}
            keyTimes="0;1"
            calcMode="linear"
          />
        </text>
      ))}
    </>
  );
}
