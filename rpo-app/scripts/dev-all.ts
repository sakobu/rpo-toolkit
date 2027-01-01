/// Runs the whole app for development: builds the WASM package and the server,
/// then keeps rpo-api and the Vite dev server running until either one stops.
///
/// Uses only Node built-ins, so it also works before `npm ci` has run.

import { type ChildProcess, spawn, spawnSync } from 'node:child_process';
import { once } from 'node:events';
import { existsSync, readdirSync, statSync } from 'node:fs';
import { constants } from 'node:os';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

type Command = {
  readonly label: string;
  readonly file: string;
  readonly args: readonly string[];
  readonly cwd: string;
};

type Tool = { readonly file: string; readonly help: string };

const ROOT = fileURLToPath(new URL('../..', import.meta.url));
const APP = fileURLToPath(new URL('..', import.meta.url));

/// A running validation or Monte Carlo job can hold the server open, so a
/// process that ignores the polite signal for this long is killed.
const SHUTDOWN_GRACE_MS = 5_000;

const TOOLS: readonly Tool[] = [
  { file: 'cargo', help: 'Install Rust from https://rustup.rs' },
  {
    file: 'wasm-pack',
    help: 'Install it with: cargo +stable install wasm-pack --locked',
  },
];

const SERVER_BINARY = resolve(ROOT, process.env.CARGO_TARGET_DIR ?? 'target', 'release/rpo-api');

/// Everything the server binary is compiled from.
const SERVER_SOURCES = [
  'Cargo.toml',
  'Cargo.lock',
  'rust-toolchain.toml',
  'rpo-core',
  'rpo-nyx',
  'rpo-api',
];

const modifiedAt = (path: string): number => statSync(path).mtimeMs;

const lastModified = (path: string): number =>
  statSync(path).isDirectory()
    ? Math.max(
        modifiedAt(path),
        ...readdirSync(path, { recursive: true, encoding: 'utf8' }).map((entry) =>
          modifiedAt(join(path, entry)),
        ),
      )
    : modifiedAt(path);

/// Cargo cannot answer this itself: the build script of nyx-space rewrites a
/// file it also watches, so every cargo call recompiles nyx-space and relinks
/// the server, which takes about a minute.
const isServerCurrent = (): boolean =>
  existsSync(SERVER_BINARY) &&
  SERVER_SOURCES.every((path) => lastModified(join(ROOT, path)) < modifiedAt(SERVER_BINARY));

const INSTALL: Command = {
  label: 'Installing web app dependencies',
  file: 'npm',
  args: ['ci'],
  cwd: APP,
};

const BUILD_SERVER: Command = {
  label: 'Building the server',
  file: 'cargo',
  args: ['build', '--release', '-p', 'rpo-api'],
  cwd: ROOT,
};

const BUILDS: readonly Command[] = [
  {
    label: 'Building the WASM package',
    file: 'wasm-pack',
    args: ['build', 'rpo-wasm', '--target', 'web'],
    cwd: ROOT,
  },
  // npm links the WASM package built above, so the install has to follow it.
  ...(existsSync(join(APP, 'node_modules')) ? [] : [INSTALL]),
  ...(isServerCurrent() ? [] : [BUILD_SERVER]),
];

/// Started directly, with no npm, npx or cargo in between, so signalling the
/// child is enough to stop it.
const SERVERS: readonly Command[] = [
  { label: 'rpo-api', file: SERVER_BINARY, args: [], cwd: ROOT },
  {
    label: 'Vite',
    file: process.execPath,
    args: ['node_modules/vite/bin/vite.js'],
    cwd: APP,
  },
];

const log = (message: string): void => console.log(`[dev:all] ${message}`);

const isMissing = ({ file }: Tool): boolean =>
  spawnSync(file, ['--version'], { cwd: ROOT, stdio: 'ignore' }).error !== undefined;

const start = ({ file, args, cwd }: Command): ChildProcess =>
  spawn(file, args, { cwd, stdio: ['ignore', 'inherit', 'inherit'] });

const isRunning = (child: ChildProcess): boolean =>
  child.exitCode === null && child.signalCode === null;

const waitForExit = async (child: ChildProcess): Promise<number> => {
  if (isRunning(child)) await once(child, 'exit');
  return child.exitCode ?? 1;
};

const stop = async (child: ChildProcess): Promise<void> => {
  if (!isRunning(child)) return;
  const forceKill = setTimeout(() => child.kill('SIGKILL'), SHUTDOWN_GRACE_MS);
  child.kill('SIGTERM');
  await waitForExit(child);
  clearTimeout(forceKill);
};

const interrupted = new Promise<number>((resolve) => {
  (['SIGINT', 'SIGTERM', 'SIGHUP'] as const).forEach((signal) =>
    process.on(signal, () => resolve(128 + constants.signals[signal])),
  );
});

/// Runs the commands side by side until one exits or the user interrupts, then
/// stops the rest. Resolves to the exit code of whichever came first.
const runUntilFirstExit = async (commands: readonly Command[]): Promise<number> => {
  const running = commands.map((command) => ({ command, child: start(command) }));
  const first = await Promise.race([
    interrupted.then((code) => ({ code, failed: null })),
    ...running.map(async ({ command, child }) => {
      const code = await waitForExit(child);
      return { code, failed: code === 0 ? null : command.label };
    }),
  ]);
  if (first.failed !== null) log(`${first.failed} failed (exit code ${first.code})`);
  await Promise.all(running.map(({ child }) => stop(child)));
  return first.code;
};

const main = async (): Promise<number> => {
  const missing = TOOLS.filter(isMissing);
  if (missing.length > 0) {
    missing.forEach(({ file, help }) => log(`${file} was not found. ${help}`));
    return 1;
  }

  for (const build of BUILDS) {
    log(build.label);
    const code = await runUntilFirstExit([build]);
    if (code !== 0) return code;
  }

  log('Starting rpo-api and Vite. Press Ctrl+C to stop both.');
  return runUntilFirstExit(SERVERS);
};

process.exit(await main());
