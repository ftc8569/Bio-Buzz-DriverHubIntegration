import { spawnSync } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const repo = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const wrapper = path.join(repo, 'robot', 'gradlew.bat');
const project = path.join(repo, 'robot', 'TeleOpCore');
const gradle = process.platform === 'win32' ? wrapper : path.join(repo, 'robot', 'gradlew');
const result = spawnSync(gradle, [
  '--project-dir', project, 'copyBrowserBundle',
], { cwd: repo, stdio: 'inherit', shell: process.platform === 'win32' });

if (result.error) throw result.error;
if (result.status !== 0) process.exit(result.status ?? 1);
