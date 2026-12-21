#!/usr/bin/env node
// Invoke from the clean pinned MechaSim checkout with node --import tsx.
import { execFileSync } from 'node:child_process';
import { closeSync, constants, fstatSync, openSync, readSync, realpathSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { pathToFileURL } from 'node:url';
import { MAX_BINDING_BYTES, MAX_BOARD_BYTES, recordPcbMetadata } from './pcb-metadata.mjs';

const PIN = '7813fcfc55e00f5772b70182b3b92f64682eedcc';
export function readBoundedFile(path, limit) {
  const fd = openSync(path, constants.O_RDONLY | (constants.O_NONBLOCK ?? 0));
  try {
    const stats = fstatSync(fd);
    if (!stats.isFile() || stats.size > limit) throw new Error('require a bounded regular file');
    const bytes = Buffer.alloc(limit + 1);
    let size = 0;
    while (size < bytes.length) {
      const n = readSync(fd, bytes, size, bytes.length - size, null);
      if (n === 0) break;
      size += n;
    }
    if (size > limit) throw new Error('file exceeded its byte budget while reading');
    return bytes.subarray(0, size);
  } finally {
    closeSync(fd);
  }
}

export async function loadPinnedPcbBridge() {
  const checkout = realpathSync(process.cwd());
  const env = Object.fromEntries(Object.entries(process.env).filter(([key]) => !key.startsWith('GIT_')));
  env.GIT_OPTIONAL_LOCKS = '0';
  env.GIT_NO_LAZY_FETCH = '1';
  env.GIT_TERMINAL_PROMPT = '0';
  const git = (args) => execFileSync('git', ['-c', 'core.fsmonitor=false', ...args], {
    cwd: checkout, env, encoding: 'utf8', timeout: 5000, maxBuffer: 64 * 1024,
    stdio: ['ignore', 'pipe', 'pipe'],
  }).trim();
  if (realpathSync(git(['rev-parse', '--show-toplevel'])) !== checkout
      || git(['rev-parse', 'HEAD']) !== PIN
      || git(['status', '--porcelain=v1', '--untracked-files=all', '--ignore-submodules=none']) !== '') {
    throw new Error('run from a clean checkout of the pinned MechaSim upstream');
  }
  const source = (name) => import(pathToFileURL(join(checkout, 'src', 'core', 'ecad', name)).href);
  const { parseSExpr } = await source('ecadNetlist.ts');
  const { importKiCadPcb } = await source('kicadBridge.ts');
  return { parseSExpr, importKiCadPcb };
}

async function run() {
  if (process.argv.length !== 4) throw new Error('usage: record-pcb.mjs BOARD.kicad_pcb BINDINGS.json');
  const board = readBoundedFile(process.argv[2], MAX_BOARD_BYTES);
  const bindings = readBoundedFile(process.argv[3], MAX_BINDING_BYTES);
  const result = recordPcbMetadata(board, bindings, await loadPinnedPcbBridge());
  process.stdout.write(JSON.stringify(result, null, 2) + '\n');
}

if (process.argv[1] && import.meta.url === pathToFileURL(resolve(process.argv[1])).href) {
  try {
    await run();
  } catch (error) {
    console.error(`PCB recording failed: ${error.message}`);
    process.exitCode = 1;
  }
}
