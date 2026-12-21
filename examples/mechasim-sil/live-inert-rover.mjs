#!/usr/bin/env node
// Explicit, simulated-only SIL experiment. It operates solely on an authored
// resistor circuit, a pinned local MechaSim instance and the inert bench host
// explicitly supplied by the operator. No sockets, hardware, controls or arbitrary circuit input.
import assert from 'node:assert/strict';
import { execFileSync, spawn } from 'node:child_process';
import { once } from 'node:events';
import { realpathSync, statSync } from 'node:fs';
import { isAbsolute, join } from 'node:path';
import { createInterface } from 'node:readline';
import { pathToFileURL } from 'node:url';

const PIN = '7813fcfc55e00f5772b70182b3b92f64682eedcc';
const MECHANICAL_HZ = 120;
const ELECTRICAL_HZ = 50;
const EXCHANGE_SAMPLES = 50;
const DRIVER_RESISTANCE_OHM = 1.2;
const SUPPLY_VOLTAGE_V = 6;
const LOAD_AT_REST_OHM = 3;
const LOAD_FEEDBACK_OHM_PER_RAD_S = 0.25;
const MAX_LOAD_OHM = 12;
const SYNTHETIC_TORQUE_PER_AMP_NM = 0.08;
const VOLTAGE_TOLERANCE_V = 1e-3;
const CURRENT_TOLERANCE_A = 2e-4;
const SETTLE_TICKS = 120;
const [, , hostInput, ...hostArgs] = process.argv;
let hostPath;

function assertion(condition, message) { if (!condition) throw new Error(message); }
function near(actual, expected, limit, label) {
  assertion(Number.isFinite(actual) && Math.abs(actual - expected) <= limit,
    `${label}: observed ${actual}, expected ${expected} within ${limit}`);
}

function pinSource() {
  const checkout = realpathSync(process.cwd());
  const env = Object.fromEntries(Object.entries(process.env).filter(([key]) => !key.startsWith('GIT_')));
  env.GIT_OPTIONAL_LOCKS = '0';
  env.GIT_NO_LAZY_FETCH = '1';
  env.GIT_TERMINAL_PROMPT = '0';
  const git = (args) => execFileSync('git', ['-c', 'core.fsmonitor=false', ...args], {
    cwd: checkout, env, encoding: 'utf8', timeout: 5000, maxBuffer: 64 * 1024,
    stdio: ['ignore', 'pipe', 'pipe'],
  }).trim();
  assertion(realpathSync(git(['rev-parse', '--show-toplevel'])) === checkout
    && git(['rev-parse', 'HEAD']) === PIN
    && git(['status', '--porcelain=v1', '--untracked-files=all', '--ignore-submodules=none']) === '',
  'run from the clean pinned MechaSim checkout');
  return checkout;
}

async function startHost() {
  const child = spawn(hostPath, hostArgs, { shell: false, stdio: ['pipe', 'pipe', 'inherit'] });
  const completion = once(child, 'close').catch((error) => [-1, error.message]);
  const timeout = setTimeout(() => child.kill(), 40000);
  timeout.unref();
  const lines = createInterface({ input: child.stdout, crlfDelay: Infinity });
  const next = lines[Symbol.asyncIterator]();
  const read = async () => {
    const item = await next.next();
    assertion(!item.done && item.value.length < 128, 'inert host ended or sent an invalid frame');
    const [tag, n, position, axleSpeed, ...extra] = item.value.split(' ');
    const state = { tick: Number(n), positionM: Number(position), axleRadPerS: Number(axleSpeed) };
    assertion(!extra.length && tag === 'sample' && Number.isInteger(state.tick)
      && Number.isFinite(state.positionM) && Number.isFinite(state.axleRadPerS),
    'inert host sent an invalid sample');
    return state;
  };
  return {
    read,
    async advance(count, torqueNm) {
      child.stdin.write(`${count} ${torqueNm}\n`);
      return read();
    },
    async finish() {
      child.stdin.end();
      const [code, signal] = await completion;
      clearTimeout(timeout);
      assertion(code === 0, `inert host exited ${code} (${signal})`);
    },
    stop() {
      clearTimeout(timeout);
      child.kill();
      lines.close();
    },
  };
}

function fixture(sign) {
  const make = (id, type, x, properties = {}) => ({
    id, type, x, y: 50, width: 64, height: 48, rotation: 0, name: id, properties,
  });
  const wire = (id, from_component, from_port, to_component, to_port) => ({
    id, from_component, from_port, to_component, to_port, points: [],
  });
  return {
    name: 'Inert rover passive electrical surrogate',
    mode: 'electrical',
    components: [
      make('supply', 'dc_supply', 20, { running: true, voltage: SUPPLY_VOLTAGE_V }),
      make('driverR', 'resistor', 120, { resistance: DRIVER_RESISTANCE_OHM, power_rating_w: 20 }),
      make('loadR', 'resistor', 220, { resistance: LOAD_AT_REST_OHM, power_rating_w: 20 }),
      make('loadMeter', 'voltmeter', 320),
    ],
    connections: [
      wire('sourceFeed', 'supply', '+', 'driverR', '1'),
      wire('signedLead', sign > 0 ? 'driverR' : 'supply', sign > 0 ? '2' : '-', 'loadR', '1'),
      wire('otherLead', sign > 0 ? 'supply' : 'driverR', sign > 0 ? '-' : '2', 'loadR', '2'),
      wire('meter1', 'loadR', '1', 'loadMeter', '+'),
      wire('meter2', 'loadR', '2', 'loadMeter', '-'),
    ],
  };
}

async function runFixture(FluidSimEngine, validateCircuitData, { direction, feedback }) {
  const checked = validateCircuitData(fixture(direction));
  assertion(checked.valid && checked.data?.mode === 'electrical',
    `authored fixture invalid: ${checked.errors.join('; ')}`);
  const { components, connections } = checked.data;
  const load = components.find((c) => c.id === 'loadR');
  assertion(load?.type === 'resistor', 'cannot change any device except the authored load resistor');

  // Exactly one continuous MechaSim engine is used for the entire circuit run.
  const engine = new FluidSimEngine();
  engine.setMode('electrical');
  near(engine.dt, 1 / ELECTRICAL_HZ, 1e-12, 'upstream electrical fixed step');

  const host = await startHost();
  const samples = [];
  try {
    let previous = await host.read();
    assert.equal(previous.tick, SETTLE_TICKS);
    const initialX = previous.positionM;
    for (let i = 1; i <= EXCHANGE_SAMPLES; i += 1) {
      const loadOhm = feedback
        ? Math.min(MAX_LOAD_OHM, LOAD_AT_REST_OHM + LOAD_FEEDBACK_OHM_PER_RAD_S * Math.abs(previous.axleRadPerS))
        : LOAD_AT_REST_OHM;
      load.properties.resistance = loadOhm;
      const electrical = engine.step(components, connections);
      near(electrical.time, i / ELECTRICAL_HZ, 1e-10, 'continuous MechaSim clock (no resets)');

      // Pin-1-relative voltage from simulated voltmeter nodes (not resistor
      // magnitude), and conventional current through the wire oriented into pin 1.
      const meter = electrical.componentStates.loadMeter;
      const lead = electrical.connectionStates.signedLead;
      assertion(meter?.portVoltages && Number.isFinite(lead?.currentA)
        && (lead.currentDirection === 1 || lead.currentDirection === -1), 'missing signed solved telemetry');
      const voltageV = meter.portVoltages['+'] - meter.portVoltages['-'];
      const currentA = lead.currentDirection * lead.currentA;
      const referenceA = direction * SUPPLY_VOLTAGE_V / (DRIVER_RESISTANCE_OHM + loadOhm);
      near(voltageV, loadOhm * referenceA, VOLTAGE_TOLERANCE_V, 'signed load voltage against divider');
      near(currentA, referenceA, CURRENT_TOLERANCE_A, 'signed load current against KCL');
      near(meter.voltage, voltageV, 0.0051, 'reported voltmeter display rounding');

      const powerIntoLoadW = voltageV * currentA;
      assertion(powerIntoLoadW > 0, 'only dissipative motoring surrogates are permitted');
      const torqueNm = SYNTHETIC_TORQUE_PER_AMP_NM * currentA;
      // Staggered solve-and-hold: ratio 120/50 = 12/5. Floor by integer
      // sample count, not accumulated floating-point seconds. After every
      // five electrical samples the two episode clocks realign exactly.
      const targetTick = SETTLE_TICKS + Math.floor(i * MECHANICAL_HZ / ELECTRICAL_HZ);
      const settledMotion = await host.advance(targetTick - previous.tick, torqueNm);
      assert.equal(settledMotion.tick, targetTick);
      samples.push({
        index: i,
        electricalTimeS: electrical.time,
        mechanicalTimeS: (settledMotion.tick - SETTLE_TICKS) / MECHANICAL_HZ,
        axleInputRadPerS: previous.axleRadPerS,
        loadOhm, voltageV, currentA, powerIntoLoadW, torqueNm,
        axleResponseRadPerS: settledMotion.axleRadPerS,
        chassisTravelM: settledMotion.positionM - initialX,
      });
      previous = settledMotion;
    }
    await host.finish();
  } catch (error) {
    host.stop();
    throw error;
  }
  return samples;
}

try {
  assertion(hostInput && isAbsolute(hostInput) && (hostArgs.length === 0 || hostArgs.length === 6),
    'supply the absolute MechaLab host binary and optionally a saved project plus five stable IDs');
  if (hostArgs.length) assertion(isAbsolute(hostArgs[0]), 'the saved project path must be absolute');
  hostPath = realpathSync(hostInput);
  assertion(statSync(hostPath).isFile(), 'the host must be a regular local binary');
  const checkout = pinSource();
  const source = (parts) => import(pathToFileURL(join(checkout, ...parts)).href);
  const { FluidSimEngine } = await source(['src', 'engine', 'simulation.ts']);
  const { validateCircuitData } = await source(['src', 'core', 'validation', 'circuitSchema.ts']);
  const forward = await runFixture(FluidSimEngine, validateCircuitData, { direction: 1, feedback: true });
  const reverse = await runFixture(FluidSimEngine, validateCircuitData, { direction: -1, feedback: true });
  const baseline = await runFixture(FluidSimEngine, validateCircuitData, { direction: 1, feedback: false });
  const repeated = await runFixture(FluidSimEngine, validateCircuitData, { direction: 1, feedback: true });
  assert.deepEqual(repeated, forward, 'the fixed forward proof must repeat on these pinned local executables');
  for (const [direction, trace] of [[1, forward], [-1, reverse]]) {
    const first = trace[0], last = trace.at(-1);
    assertion(last.loadOhm > first.loadOhm + 0.05 && Math.abs(last.currentA) < Math.abs(first.currentA) - 0.01,
      'mechanical response did not measurably change the electrical load/current');
    assertion(Math.abs(last.voltageV) > Math.abs(first.voltageV) + 0.01,
      'electrical terminal voltage did not measurably respond to changing load');
    assertion(direction * last.chassisTravelM > 0.025 && direction * last.axleResponseRadPerS > 0.1,
      'signed electrical response did not measurably move the simulated rover');
    assert.equal(last.electricalTimeS, 1);
    assert.equal(last.mechanicalTimeS, 1);
    assert(trace.every((sample) => direction * sample.voltageV > 0 && direction * sample.currentA > 0));
  }
  assertion(baseline.every(({ loadOhm }) => loadOhm === LOAD_AT_REST_OHM),
    'frozen-load baseline did not remain frozen');
  assertion(baseline.at(-1).currentA - forward.at(-1).currentA > 0.01,
    'closed-loop load result is indistinguishable from no feedback');
  process.stdout.write(JSON.stringify({
    schemaVersion: 1,
    source: {
      repository: 'BayazidHabibSiddikee/MechaSim',
      revision: PIN,
      runner: 'FluidSimEngine.step/electrical-live-resistor-proof-v1',
    },
    mechanicalFixture: hostArgs.length ? {
      type: 'explicit-saved-axles',
      chassisBody: hostArgs[1], rearWheelBody: hostArgs[2], frontWheelBody: hostArgs[3],
      rearJoint: hostArgs[4], frontJoint: hostArgs[5],
    } : { type: 'inert-default-bench' },
    clocks: { electricalHz: ELECTRICAL_HZ, mechanicalHz: MECHANICAL_HZ, initialMechanicalSettleTicks: SETTLE_TICKS },
    scope: 'live passive software-only load feedback; no winding dynamics, back-EMF, regenerative braking or hardware',
    forward, reverse, frozenForwardBaseline: baseline, deterministicForwardReplay: true,
  }, null, 2) + '\n');
} catch (error) {
  console.error(`Inert rover SIL proof failed: ${error.message}`);
  process.exitCode = 1;
}
