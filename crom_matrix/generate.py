#!/usr/bin/env python3
# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The cells of the matrix of D-173, from matrix.yaml.

As a module: `cells(language)` gives every cell with what the test needs, and why the ones
that do not apply do not. As a program: `generate.py <language> <output>` writes the table of
features and models that the program of that language dispatches on, so that a feature or a
model added to matrix.yaml does not build until the language has it (or the table says why
not); `generate.py --table` prints the whole matrix.
"""

import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def load(path=os.path.join(HERE, 'matrix.yaml')):
    with open(path) as f:
        table = yaml.safe_load(f)
    for key in ('languages', 'models', 'features'):
        if not isinstance(table.get(key), dict) or not table[key]:
            raise ValueError(f'matrix.yaml: {key} must name at least one')
    known = set(table['languages']) | set(table['models'])
    for name, model in table['models'].items():
        for key in model:
            if key not in ('says', 'steps', 'thread', 'woken', 'not_applicable'):
                raise ValueError(f'matrix.yaml: models.{name}: unknown key {key!r}')
        for lang in model.get('not_applicable', {}) or {}:
            if lang not in table['languages']:
                raise ValueError(f'matrix.yaml: models.{name}.not_applicable: {lang!r} is not a language')
    for name, feature in table['features'].items():
        for key in feature:
            if key not in ('says', 'clock', 'two_steps', 'not_applicable', 'open', 'prints', 'ends', 'daemon'):
                raise ValueError(f'matrix.yaml: features.{name}: unknown key {key!r}')
        for section in ('not_applicable', 'open'):
            for where in feature.get(section, {}) or {}:
                parts = where.split()
                if not parts or len(parts) > 2 or any(p not in known for p in parts):
                    raise ValueError(f'matrix.yaml: features.{name}.{section}: {where!r} is not a language, a model '
                                     'or "<language> <model>"')
    return table


def _said(section, language, model):
    for where in (f'{language} {model}', model, language):
        if where in section:
            return section[where]
    return None


def cells(language=None, table=None):
    """Every cell, or those of `language`: dicts with language, feature, model, status
    ('run', 'not_applicable' or 'open'), why, clock, woken, prints, ends and daemon."""
    table = table or load()
    found = []
    for lang in table['languages']:
        if language is not None and lang != language:
            continue
        for name, feature in table['features'].items():
            for model, how in table['models'].items():
                cell = dict(language=lang, feature=name, model=model, status='run', why='',
                            clock=float(feature.get('clock', 20.0)), woken=how.get('woken', 'clock'),
                            prints=feature.get('prints', []), ends=feature.get('ends', 'on SIGINT'),
                            daemon=feature.get('daemon', {}))
                missing = _said(feature.get('not_applicable', {}) or {}, lang, model)
                missing = missing or (how.get('not_applicable') or {}).get(lang)
                if feature.get('two_steps') and how['steps'] == 'one':
                    missing = missing or (f'{model} has one step: the feature needs a second step to work with')
                opened = _said(feature.get('open', {}) or {}, lang, model)
                if missing:
                    cell.update(status='not_applicable', why=missing)
                elif opened:
                    cell.update(status='open', why=opened)
                found.append(cell)
    return found


def write(language, output, table=None):
    """The dispatch table of `language`: its features and models, in the order of the table."""
    table = table or load()
    if language not in table['languages']:
        raise ValueError(f'{language!r} is not a language of the matrix')
    features, models = list(table['features']), list(table['models'])
    if language == 'cpp':
        text = ('// Generated from matrix.yaml by generate.py: do not edit.\n#pragma once\n'
                '#define MATRIX_FEATURES(X) ' + ' '.join(f'X({f})' for f in features) + '\n'
                '#define MATRIX_MODELS(X) ' + ' '.join(f'X({m})' for m in models) + '\n')
    elif language == 'rust':
        def camel(name):
            return ''.join(part.capitalize() for part in name.split('_'))
        text = ('// Generated from matrix.yaml by generate.py: do not edit.\n'
                'pub fn feature(name: &str) -> Option<fn(crate::Making) -> Result<(), crom::Error>> {\n'
                '    match name {\n'
                + ''.join(f'        "{f}" => Some(crate::features::{f}),\n' for f in features)
                + '        _ => None,\n    }\n}\n\n'
                'pub fn model(name: &str) -> Option<crate::Model> {\n    match name {\n'
                + ''.join(f'        "{m}" => Some(crate::Model::{camel(m)}),\n' for m in models)
                + '        _ => None,\n    }\n}\n')
    elif language == 'python':
        text = ('# Generated from matrix.yaml by generate.py: do not edit.\n'
                f'FEATURES = {features!r}\nMODELS = {models!r}\n')
    elif language == 'typescript':
        text = ('// Generated from matrix.yaml by generate.py: do not edit.\n'
                'export const FEATURES = [' + ', '.join(f"'{f}'" for f in features) + '] as const;\n'
                'export const MODELS = [' + ', '.join(f"'{m}'" for m in models) + '] as const;\n'
                'export type FeatureName = typeof FEATURES[number];\n'
                'export type ModelName = typeof MODELS[number];\n')
    elif language == 'ada':
        def enum(names):
            return ',\n      '.join(f'F_{n}' if names is features else f'M_{n}' for n in names)
        text = ('--  Generated from matrix.yaml by generate.py: do not edit.\n'
                'package Matrix_Table is\n'
                f'   type Feature_Name is\n     ({enum(features)});\n'
                f'   type Model_Name is\n     ({enum(models)});\n'
                'end Matrix_Table;\n')
    else:
        raise ValueError(f'no generator for {language}')
    os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
    # Written only when it changes, so that a build does not start again for nothing.
    if not os.path.exists(output) or open(output).read() != text:
        with open(output, 'w') as f:
            f.write(text)


def main(argv):
    if argv[1:] == ['--table']:
        for cell in cells():
            print(f"{cell['language']:<11}{cell['feature']:<17}{cell['model']:<16}{cell['status']:<15}{cell['why']}")
        return 0
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    write(argv[1], argv[2])
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
