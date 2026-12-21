import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import { MAX_BOARD_BYTES, recordPcbMetadata } from './pcb-metadata.mjs';
import { loadPinnedPcbBridge } from './record-pcb.mjs';

const pinned = await loadPinnedPcbBridge();
const board = readFileSync(new URL('./fixtures/inert-rover-board.kicad_pcb', import.meta.url));
const bindings = readFileSync(new URL('./fixtures/inert-rover-bindings.json', import.meta.url));
const record = (bytes = board, map = bindings) => recordPcbMetadata(bytes, map, pinned);
const changeBoard = (find, replace) => {
  const source = board.toString();
  const updated = source.replace(find, replace);
  assert.notEqual(updated, source);
  return Buffer.from(updated);
};
const changeBindings = (change) => {
  const value = JSON.parse(bindings);
  change(value);
  return Buffer.from(JSON.stringify(value));
};

test('real pinned MechaSim bridge preserves qualified refdes, pad labels and assigned nets', () => {
  const report = record();
  assert.equal(report.geometry.units, 'mm');
  assert.deepEqual(report.geometry.outline, {
    kind: 'source-edge-cuts-bounds-only', minX: 10, minY: 15, maxX: 70, maxY: 50,
    primitiveCount: 2, topologyVerified: false, authoritativeStepPresent: false,
  });
  const pad = report.connectivity.pads.find((pad) => pad.designator === 'J1' && pad.pin === '1');
  assert.deepEqual(pad, {
    designator: 'J1', pin: '1', assignedNet: 'VIN_DEMO',
    padPreviewXmmFromBounds: 10, padPreviewYmmFromBounds: 8,
    binding: JSON.parse(bindings).bindings.map(({ componentId, portId }) => ({ componentId, portId }))[0],
  });
  assert.deepEqual(report.connectivity.pads.map((pad) => pad.assignedNet),
    ['VIN_DEMO', 'GND_DEMO', 'VIN_DEMO', 'GND_DEMO']);
  assert.match(report.connectivity.basis, /no trace continuity/);
  assert.deepEqual(report, record());
});

test('bounds never substitute the bridge width clamp for raw KiCad units', () => {
  const small = changeBoard('(end 70 50)', '(end 30 35)');
  const report = record(small);
  assert.equal(report.geometry.outline.minX, 10);
  // The separate inner rectangle extends to x44 and y36. These are bounds of
  // all supported primitives, not an assertion of valid board topology.
  assert.equal(report.geometry.outline.maxX, 44);
  assert.equal(report.geometry.outline.maxY, 36);
  assert.equal(report.geometry.outline.topologyVerified, false);
});

test('unbound pads remain unbound and incorrect case or unknown pins fail', () => {
  const partial = record(board, changeBindings((v) => v.bindings.pop()));
  assert.equal(partial.connectivity.pads.find((pad) => pad.designator === 'J2' && pad.pin === '2').binding, null);
  for (const [field, value] of [['designator', 'j1'], ['pin', '9']]) {
    assert.throws(() => record(board, changeBindings((v) => { v.bindings[0][field] = value; })), /exact case-sensitive/);
  }
});

test('duplicate port identities, nil UUIDs and conflicting component bindings fail', () => {
  assert.throws(() => record(board, changeBindings((v) => {
    v.bindings[1].portId = v.bindings[0].portId;
  })), /duplicate PCB pin or MechaLab port/);
  assert.throws(() => record(board, changeBindings((v) => {
    v.bindings[0].portId = '00000000-0000-0000-0000-000000000000';
  })), /invalid explicit/);
  assert.throws(() => record(board, changeBindings((v) => {
    v.bindings[1].componentId = v.bindings[2].componentId;
  })), /multiple MechaLab components/);
});

test('missing references, duplicate pin labels and net-table conflicts are rejected before importer defaults', () => {
  assert.throws(() => record(changeBoard('(property "Reference" "J1"', '(property "Other" "J1"')), /literal reference/);
  assert.throws(() => record(changeBoard('(pad "2" thru_hole', '(pad "1" thru_hole')), /duplicate pin/);
  assert.throws(() => record(changeBoard('(net 1 "VIN_DEMO"))', '(net 1 "GND_DEMO"))')), /disagrees/);
});

test('invalid or unsupported geometry and resource budgets fail closed', () => {
  assert.throws(() => record(changeBoardAllEdgesMissing()), /explicit bounded Edge.Cuts/);
  assert.throws(() => record(changeBoard('(gr_rect (start 10 15)', '(gr_arc (start 10 15)')), /unsupported Edge.Cuts primitive/);
  assert.throws(() => record(Buffer.alloc(MAX_BOARD_BYTES + 1, 32)), /byte budget/);
  assert.throws(() => record(Buffer.from('('.repeat(30) + ')'.repeat(30))), /S-expression budget/);
});
function changeBoardAllEdgesMissing() {
  return Buffer.from(board.toString().replaceAll('(layer "Edge.Cuts")', '(layer "Dwgs.User")'));
}
