// Pure bounded metadata projection from a small, explicit subset of KiCad PCB files.
// The caller supplies parseSExpr and importKiCadPcb from the verified MechaSim pin.
import { createHash } from 'node:crypto';

export const MAX_BOARD_BYTES = 128 * 1024;
export const MAX_BINDING_BYTES = 64 * 1024;
const MAX_DEPTH = 24;
const MAX_LISTS = 4096;
const MAX_FOOTPRINTS = 32;
const MAX_PADS = 256;
const MAX_COPPER_ITEMS = 256;
const REPOSITORY = 'BayazidHabibSiddikee/MechaSim';
const REVISION = '7813fcfc55e00f5772b70182b3b92f64682eedcc';
const ID = /^[A-Za-z0-9_+.-]{1,64}$/;
const UUID = /^[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}$/;
const NIL_UUID = '00000000-0000-0000-0000-000000000000';

function need(condition, message) {
  if (!condition) throw new Error(message);
}
const children = (node, head) => node.slice(1).filter((child) => Array.isArray(child) && child[0] === head);
function atMostOne(node, head) {
  const rows = children(node, head);
  need(rows.length <= 1, `duplicate ${head} declaration`);
  return rows[0];
}
function keyFor(designator, pin) { return `${designator}\x00${pin}`; }
function compare(a, b) { return a < b ? -1 : a > b ? 1 : 0; }
function validUuid(value) { return typeof value === 'string' && UUID.test(value) && value !== NIL_UUID; }

function utf8(input, limit, label) {
  need(input instanceof Uint8Array, `${label} requires UTF-8 bytes`);
  need(input.length > 0 && input.length <= limit, `${label} exceeds its byte budget or is empty`);
  return new TextDecoder('utf-8', { fatal: true }).decode(input);
}

// Guard the recursive upstream parser before feeding it any text. This is not a
// second KiCad parser: it checks only local byte/depth/list limits and balancing.
function preflight(text) {
  let depth = 0;
  let lists = 0;
  let inQuote = false;
  let escaped = false;
  for (const char of text) {
    if (inQuote) {
      if (escaped) escaped = false;
      else if (char === '\\') escaped = true;
      else if (char === '"') inQuote = false;
      continue;
    }
    if (char === '"') inQuote = true;
    if (char === '(') {
      depth += 1;
      lists += 1;
      need(depth <= MAX_DEPTH && lists <= MAX_LISTS, 'KiCad input exceeds its S-expression budget');
    } else if (char === ')') {
      depth -= 1;
      need(depth >= 0, 'unbalanced KiCad parentheses');
    }
    need(char !== '\x00', 'unexpected NUL in KiCad input');
  }
  need(depth === 0 && !inQuote, 'unterminated KiCad list or string');
}

function finiteCoordinate(token) {
  need(typeof token === 'string' && /^-?(?:\d+(?:\.\d+)?|\.\d+)$/.test(token),
    'invalid KiCad Edge.Cuts coordinate');
  const value = Number(token);
  need(Number.isFinite(value) && Math.abs(value) <= 10000, 'KiCad Edge.Cuts coordinate out of bounds');
  return value;
}
function point(node) {
  need(node?.length === 3, 'missing or invalid KiCad Edge.Cuts endpoint');
  return [finiteCoordinate(node[1]), finiteCoordinate(node[2])];
}

function outlineMetadata(board) {
  const features = board.slice(1).filter((node) => Array.isArray(node)
    && typeof node[0] === 'string' && node[0].startsWith('gr_') && atMostOne(node, 'layer')?.[1] === 'Edge.Cuts');
  need(features.length > 0 && features.length <= 128, 'require explicit bounded Edge.Cuts geometry; no preview auto-fit');
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  function include([x, y]) {
    minX = Math.min(minX, x); maxX = Math.max(maxX, x);
    minY = Math.min(minY, y); maxY = Math.max(maxY, y);
  }
  for (const feature of features) {
    if (feature[0] === 'gr_rect' || feature[0] === 'gr_line') {
      include(point(atMostOne(feature, 'start')));
      include(point(atMostOne(feature, 'end')));
    } else if (feature[0] === 'gr_poly') {
      const pts = atMostOne(feature, 'pts');
      const xy = pts && children(pts, 'xy');
      need(xy?.length >= 3, 'invalid KiCad Edge.Cuts polygon');
      for (const p of xy) include(point(p));
    } else {
      throw new Error(`unsupported Edge.Cuts primitive ${feature[0]}; use KiCad STEP for geometry`);
    }
  }
  // The pinned bridge falls back to fitted geometry for width <5 mm. Do not
  // silently give its fitted footprint positions an Edge.Cuts-based meaning.
  need(maxX - minX >= 5 && maxY > minY, 'Edge.Cuts bounds are degenerate or unsupported by the bridge');
  return {
    kind: 'source-edge-cuts-bounds-only',
    minX, minY, maxX, maxY,
    primitiveCount: features.length,
    topologyVerified: false,
    authoritativeStepPresent: false,
  };
}

function parseBoardPins(board) {
  const netsById = new Map();
  const netNames = new Set();
  for (const entry of children(board, 'net')) {
    const [_, id, name] = entry;
    need(entry.length === 3 && /^(?:0|[1-9]\d{0,8})$/.test(id)
      && typeof name === 'string' && name.trim() === name && name.length <= 256
      && !/[\u0000-\u001f\u007f]/.test(name) && ((id === '0') === (name === '')),
    'unsupported or invalid numeric KiCad net declaration');
    need(!netsById.has(id) && !netNames.has(name) && netsById.size < MAX_PADS, 'duplicate or excessive KiCad nets');
    netsById.set(id, name);
    netNames.add(name);
  }
  need(children(board, 'segment').length + children(board, 'via').length <= MAX_COPPER_ITEMS,
    'KiCad board exceeds bridge copper-item budget');

  const footprintNodes = board.slice(1).filter((node) => Array.isArray(node)
    && ['footprint', 'module'].includes(node[0]));
  need(footprintNodes.length > 0 && footprintNodes.length <= MAX_FOOTPRINTS, 'require a small explicit KiCad footprint set');
  const pins = new Map();
  const designators = new Set();
  for (const footprint of footprintNodes) {
    const refs = [
      ...children(footprint, 'property').filter((node) => node[1] === 'Reference'),
      ...children(footprint, 'fp_text').filter((node) => node[1] === 'reference'),
    ];
    const ref = refs[0]?.[2];
    need(refs.length === 1 && typeof ref === 'string' && ID.test(ref), 'footprint has no unambiguous literal reference designator');
    need(!designators.has(ref), 'duplicate KiCad reference designator');
    designators.add(ref);
    const pads = children(footprint, 'pad');
    need(pads.length > 0, 'footprint has no explicit pads in supported PCB subset');
    for (const pad of pads) {
      const pin = pad[1];
      need(typeof pin === 'string' && ID.test(pin), 'pad has no literal pin number or identifier');
      const key = keyFor(ref, pin);
      need(!pins.has(key) && pins.size < MAX_PADS, 'duplicate pin or excessive PCB size');
      const net = atMostOne(pad, 'net');
      let assignedNet = null;
      if (net) {
        const id = net[1];
        need((net.length === 2 || net.length === 3) && netsById.has(id), 'pad references an unknown KiCad net');
        const name = netsById.get(id);
        need(net.length !== 3 || net[2] === name, 'pad net name disagrees with numeric KiCad net table');
        assignedNet = name || null;
      }
      pins.set(key, { designator: ref, pin, assignedNet });
    }
  }
  return { pins, designators };
}

function parseBindings(bindingBytes, sourcePins) {
  const parsed = JSON.parse(utf8(bindingBytes, MAX_BINDING_BYTES, 'explicit binding JSON'));
  need(parsed && Object.keys(parsed).sort().join(',') === 'bindings,schemaVersion'
    && parsed.schemaVersion === 1 && Array.isArray(parsed.bindings)
    && parsed.bindings.length > 0 && parsed.bindings.length <= sourcePins.size, 'invalid bounded PCB binding envelope');
  const byKey = new Map(), byRef = new Map(), byComponent = new Map(), ports = new Set();
  for (const row of parsed.bindings) {
    need(row && Object.keys(row).sort().join(',') === 'componentId,designator,pin,portId'
      && typeof row.designator === 'string' && ID.test(row.designator)
      && typeof row.pin === 'string' && ID.test(row.pin)
      && validUuid(row.componentId) && validUuid(row.portId)
      && row.componentId !== row.portId, 'invalid explicit reference/pin/UUID binding');
    const key = keyFor(row.designator, row.pin);
    need(sourcePins.has(key), 'binding has no exact case-sensitive KiCad refdes/pin match');
    need(!byKey.has(key) && !ports.has(row.portId), 'duplicate PCB pin or MechaLab port binding');
    need(!byRef.has(row.designator) || byRef.get(row.designator) === row.componentId,
      'one KiCad designator maps to multiple MechaLab components');
    need(!byComponent.has(row.componentId) || byComponent.get(row.componentId) === row.designator,
      'one MechaLab component maps to multiple KiCad designators');
    byRef.set(row.designator, row.componentId); byComponent.set(row.componentId, row.designator);
    byKey.set(key, { componentId: row.componentId, portId: row.portId }); ports.add(row.portId);
  }
  return byKey;
}

export function recordPcbMetadata(boardBytes, bindingBytes, { parseSExpr, importKiCadPcb }) {
  const boardText = utf8(boardBytes, MAX_BOARD_BYTES, 'KiCad board');
  preflight(boardText);
  const parsed = parseSExpr(boardText);
  const board = parsed[0];
  need(parsed.length === 1 && Array.isArray(board) && board[0] === 'kicad_pcb', 'require one KiCad PCB root');
  const sourceFormatVersion = atMostOne(board, 'version')?.[1];
  need(typeof sourceFormatVersion === 'string' && /^20\d{6}$/.test(sourceFormatVersion), 'missing KiCad board format version');

  const bounds = outlineMetadata(board);
  const { pins, designators } = parseBoardPins(board);
  const bindings = parseBindings(bindingBytes, pins);
  const bridge = importKiCadPcb(boardText);
  need(bridge.footprintCount === designators.size, 'bridge footprint scope differs from the qualified PCB source');
  const seen = new Set();
  const pads = [];
  for (const footprint of bridge.layout.footprints) {
    need(designators.has(footprint.designator), 'bridge produced a synthetic reference designator');
    for (const pad of footprint.pads) {
      const key = keyFor(footprint.designator, pad.portLabel);
      const source = pins.get(key);
      need(source && !seen.has(key) && source.assignedNet === pad.netName, 'bridge pad identity differs from the qualified PCB source');
      need(Number.isFinite(pad.xMm) && Number.isFinite(pad.yMm), 'bridge pad preview position is invalid');
      seen.add(key);
      pads.push({
        ...source,
        padPreviewXmmFromBounds: pad.xMm,
        padPreviewYmmFromBounds: pad.yMm,
        binding: bindings.get(key) ?? null,
      });
    }
  }
  need(seen.size === pins.size, 'bridge omitted qualified PCB pins');
  pads.sort((a, b) => compare(a.designator, b.designator) || compare(a.pin, b.pin));
  return {
    schemaVersion: 1,
    source: {
      repository: REPOSITORY,
      revision: REVISION,
      adapter: 'KiCadPcb.metadata-v1',
      formatVersion: sourceFormatVersion,
      boardSha256: createHash('sha256').update(boardBytes).digest('hex'),
    },
    geometry: { units: 'mm', boardCoordinates: 'source KiCad axes; not a MechaLab transform', outline: bounds },
    connectivity: { basis: 'board-assigned pad nets; no trace continuity, schematic or manufacturing verification', pads },
  };
}
