#!/usr/bin/env node
// Explicit opt-in recorder for one fixed, headless simulated motor fixture.
// Run from the clean, detached pinned MechaSim checkout using node --import tsx.
// No device APIs, network requests or arbitrary circuit input.
import { execFileSync } from 'node:child_process';
import { realpathSync } from 'node:fs';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';

const REPO = 'BayazidHabibSiddikee/MechaSim';
const PIN = '7813fcfc55e00f5772b70182b3b92f64682eedcc';
const TOOL = 'FluidSimEngine.step/electrical-v1';
const MOTOR_ID = 'val_motor';
const STEPS = 10;
const STEP_MS = 20;
const DURATION_MS = STEPS * STEP_MS;
const MAX_RECORDING_BYTES = 1024 * 1024;
const MAX_COMPONENTS = 500;
const MAX_CONNECTIONS = 1000;
const EXPECTED_RPM = (12 * (12 / 12.2) / 12) * 3000 * 0.86;
const EXPECTED_RPM_REL_TOLERANCE = 0.02;

function invariant(condition, message) {
  if (!condition) {
    throw new Error(message);
  }
}

function git(args, cwd) {
  const env = { ...process.env };
  for (const key of Object.keys(env)) {
    if (key.startsWith('GIT_')) {
      delete env[key];
    }
  }
  env.GIT_OPTIONAL_LOCKS = '0';
  env.GIT_NO_LAZY_FETCH = '1';
  env.GIT_TERMINAL_PROMPT = '0';
  // These are read-only commands against the local checkout, never git fetch.
  return execFileSync('git', ['-c', 'core.fsmonitor=false', ...args], {
    cwd, env, encoding: 'utf8', timeout: 5000, maxBuffer: 64 * 1024,
    stdio: ['ignore', 'pipe', 'pipe'],
  }).trim();
}

const sourceModule = (checkout, parts) => import(pathToFileURL(join(checkout, ...parts)).href);

async function record() {
  invariant(process.argv.length === 2, 'This recorder accepts no arguments or external circuit input.');
  const checkout = realpathSync(process.cwd());
  invariant(
    realpathSync(git(['rev-parse', '--show-toplevel'], checkout)) === checkout,
    'Run from the root of the pinned MechaSim checkout.',
  );
  invariant(git(['rev-parse', 'HEAD'], checkout) === PIN, 'MechaSim HEAD does not match the verified pinned source.');
  invariant(
    git(['status', '--porcelain=v1', '--untracked-files=all', '--ignore-submodules=none'], checkout) === '',
    'The pinned checkout must have no uncommitted or untracked source changes.',
  );

  const { buildEsp32MotorCoSimPresetCircuit } = await sourceModule(checkout, ['src', 'engine', 'validationLab.ts']);
  const { validateCircuitData } = await sourceModule(checkout, ['src', 'core', 'validation', 'circuitSchema.ts']);
  const { FluidSimEngine } = await sourceModule(checkout, ['src', 'engine', 'simulation.ts']);

  const source = buildEsp32MotorCoSimPresetCircuit();
  invariant(source.components.length <= MAX_COMPONENTS && source.connections.length <= MAX_CONNECTIONS,
    'The pinned motor demo exceeds its supported circuit bounds.');
  const checked = validateCircuitData(source);
  invariant(checked.valid && checked.data?.mode === 'electrical', 'The pinned motor circuit failed electrical-mode validation.');
  const { components, connections } = checked.data;
  invariant(components.some((c) => c.id === MOTOR_ID && c.type === 'dc_motor'),
    'The explicit pinned DC motor identity is missing.');

  const engine = new FluidSimEngine();
  engine.setMode('electrical');
  invariant(engine.mode === 'electrical' && engine.dt * 1000 === STEP_MS, 'Unexpected engine mode or timestep.');
  let finalState;
  for (let i = 0; i < STEPS; i += 1) {
    finalState = engine.step(components, connections);
  }
  invariant(finalState?.time === DURATION_MS / 1000, 'Final snapshot does not match the 200 ms fixed-step clock.');

  const motor = finalState.componentStates[MOTOR_ID];
  invariant(
    motor && Number.isFinite(motor.voltage) && Number.isFinite(motor.currentA)
      && motor.currentA >= 0 && Number.isFinite(motor.speed),
    'The final snapshot is missing finite DC motor telemetry.',
  );
  invariant(Math.abs(motor.speed - EXPECTED_RPM) / EXPECTED_RPM <= EXPECTED_RPM_REL_TOLERANCE,
    'The headless DC motor speed did not match the pinned upstream reference benchmark.');

  const output = JSON.stringify({
    schemaVersion: 1,
    source: { repository: REPO, revision: PIN, tool: TOOL },
    units: { voltage: 'V', current: 'A', speed: 'rpm' },
    result: {
      stepsExecuted: STEPS,
      durationMs: DURATION_MS,
      simulatedDurationMs: DURATION_MS,
      stepMs: STEP_MS,
      finalState,
    },
  }, null, 2) + '\n';
  invariant(Buffer.byteLength(output, 'utf8') <= MAX_RECORDING_BYTES, 'The final recording exceeds 1 MiB.');
  process.stdout.write(output);
}

try {
  await record();
} catch (error) {
  console.error(`MechaSim motor recording failed: ${error.message}`);
  process.exitCode = 1;
}
