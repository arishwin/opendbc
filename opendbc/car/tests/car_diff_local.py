#!/usr/bin/env python3
"""Compare local Myvi CAN replays without uploading logs or reference files.

Pass continuous, numerically ordered rlogs to both replay invocations. To
compare actuator commands, first extract controls with the recording's cereal
and car schemas. Run this script from each checkout with PYTHONPATH set to that
checkout. The output is open-loop: the recorded vehicle response is fixed.
"""
import argparse
from collections import Counter, defaultdict
from contextlib import contextmanager
from itertools import chain, zip_longest
import io
import json
from pathlib import Path
from unittest.mock import patch

import zstandard


@contextmanager
def json_lines(path, mode):
  with Path(path).open(mode + 'b') as file:
    if mode == 'r':
      stream = zstandard.ZstdDecompressor().stream_reader(file)
    else:
      stream = zstandard.ZstdCompressor(level=3).stream_writer(file)
    with io.TextIOWrapper(stream, encoding='utf-8') as text:
      yield text


def write_line(stream, row):
  stream.write(json.dumps(row, separators=(',', ':')) + '\n')


def extract_controls(args):
  # Load the full recording schema in its own process. Car Diff uses a reduced
  # Event schema with the same Cap'n Proto ID.
  import capnp

  schema = Path(args.schema).resolve()
  car_schema_dir = str(Path(args.car_schema_dir).resolve())
  log = capnp.load(str(schema), imports=[str(schema.parent), car_schema_dir])
  with json_lines(args.output, 'w') as output:
    count = 0
    for path in args.logs:
      with Path(path).open('rb') as file, zstandard.ZstdDecompressor().stream_reader(file) as decoded:
        events = log.Event.read_multiple_bytes(decoded.read())
      for event in events:
        if event.which() != 'carControl':
          continue
        control = event.carControl
        write_line(output, [event.logMonoTime, {
          'enabled': control.enabled,
          'latActive': control.latActive,
          'longActive': control.longActive,
          'actuators': {'accel': control.actuators.accel, 'torque': control.actuators.torque},
          'cruiseControl': {'cancel': control.cruiseControl.cancel},
          'hudControl': {'leadVisible': control.hudControl.leadVisible,
                         'leftLaneVisible': control.hudControl.leftLaneVisible,
                         'rightLaneVisible': control.hudControl.rightLaneVisible},
        }])
        count += 1
    if count == 0:
      raise ValueError('No carControl events found. Use full-rate rlogs.')
  print(f'Extracted {count:,} control requests')


def replay(args):
  from opendbc.car import structs
  from opendbc.car.can_definitions import CanData
  from opendbc.car.logreader import LogReader
  from opendbc.car.perodua import carstate
  from opendbc.car.perodua.interface import CarInterface
  from opendbc.car.perodua.values import CAR

  def can_events():
    for path in args.logs:
      yield from (event for event in LogReader(path, only_union_types=True, sort_by_time=True) if event.which() == 'can')

  events = iter(can_events())
  first = next(events, None)
  if first is None:
    raise ValueError('No CAN events found. Use full-rate rlogs.')
  now = first.logMonoTime
  params = CarInterface.get_non_essential_params(CAR.MYVI)
  control = structs.CarControl().as_reader()
  controls = iter(())
  if args.controls:
    with json_lines(args.controls, 'r') as trace:
      controls = iter(sorted(map(json.loads, trace), key=lambda item: item[0]))
  pending = next(controls, None)
  if args.controls and pending is None:
    raise ValueError('Control trace is empty')
  count = 0
  with patch.object(carstate, 'time', lambda: now / 1e9), json_lines(args.output, 'w') as output:
    interface = CarInterface(params)
    write_line(output, params.to_dict())
    for event in chain((first,), events):
      timestamp = event.logMonoTime
      if timestamp < now:
        raise ValueError('CAN timestamps went backwards. Supply rlogs in segment order.')
      now = timestamp
      frames = [CanData(frame.address, frame.dat, frame.src) for frame in event.can]
      state = interface.update([(now, frames)])
      while pending is not None and pending[0] <= now:
        control = structs.CarControl(**pending[1]).as_reader()
        pending = next(controls, None)
      actuators, sends = interface.apply(control, now)
      commands = {str(address): payload.hex() for address, payload, _ in sends if address in (464, 625, 627)}
      write_line(output, [now, state.to_dict(), actuators.speed, commands])
      count += 1
  print(f'Replayed {count:,} CAN batches into {args.output}')


def compare(args):
  from opendbc.car.tests.car_diff import IGNORE_FIELDS, TOLERANCE, dict_diff

  differences = Counter()
  deprecated_differences = Counter()
  command_differences = Counter()
  samples = defaultdict(list)
  max_numeric_delta = defaultdict(float)
  with json_lines(args.reference, 'r') as old, json_lines(args.candidate, 'r') as new:
    params = dict_diff(json.loads(next(old)), json.loads(next(new)), ignore=IGNORE_FIELDS, tolerance=TOLERANCE)
    count = 0
    for reference, candidate in zip_longest(old, new):
      if reference is None or candidate is None:
        raise ValueError('Replays have different lengths')
      ts, state, _, commands = json.loads(reference)
      new_ts, new_state, _, new_commands = json.loads(candidate)
      if ts != new_ts:
        raise ValueError(f'CAN timestamps differ at batch {count}')
      count += 1
      for _, field, (before, after) in dict_diff(state, new_state, ignore=IGNORE_FIELDS, tolerance=TOLERANCE):
        if any(part == 'deprecated' or part.endswith('DEPRECATED') for part in field.split('.')):
          deprecated_differences[field] += 1
          continue
        differences[field] += 1
        if len(samples[field]) < 3:
          samples[field].append([ts, before, after])
        if isinstance(before, (int, float)) and isinstance(after, (int, float)):
          max_numeric_delta[field] = max(max_numeric_delta[field], abs(after - before))
      for address in commands.keys() | new_commands.keys():
        if commands.get(address) != new_commands.get(address):
          command_differences[address] += 1
  report = {'canBatches': count, 'carParams': sorted(params),
            'carState': {field: {'count': differences[field], 'maxAbsDelta': max_numeric_delta.get(field),
                                 'samples': samples[field]} for field in sorted(differences)},
            'deprecatedCarStateFields': dict(sorted(deprecated_differences.items())),
            'differentCommandFrames': dict(sorted(command_differences.items()))}
  print(json.dumps(report, indent=2))


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  modes = parser.add_subparsers(required=True)
  extract = modes.add_parser('extract-controls')
  extract.add_argument('--schema', required=True, help='log.capnp for the recorded openpilot build')
  extract.add_argument('--car-schema-dir', required=True, help='Directory containing the recording’s car.capnp')
  extract.add_argument('output')
  extract.add_argument('logs', nargs='+')
  extract.set_defaults(run=extract_controls)
  capture = modes.add_parser('replay')
  capture.add_argument('--controls', help='Logged control requests saved by extract-controls')
  capture.add_argument('output')
  capture.add_argument('logs', nargs='+')
  capture.set_defaults(run=replay)
  diff = modes.add_parser('compare')
  diff.add_argument('reference')
  diff.add_argument('candidate')
  diff.set_defaults(run=compare)
  args = parser.parse_args()
  args.run(args)


if __name__ == '__main__':
  main()
