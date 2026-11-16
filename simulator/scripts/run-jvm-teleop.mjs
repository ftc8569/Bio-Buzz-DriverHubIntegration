import { existsSync, readFileSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const scriptsDir = path.dirname(fileURLToPath(import.meta.url));
const repo = path.resolve(scriptsDir, '../..');
const configPath = path.resolve(scriptsDir, '../robot-bridge.json');
const config = JSON.parse(readFileSync(configPath, 'utf8'));
if (!config || typeof config.projectDir !== 'string' || !config.projectDir.trim()) {
  throw new Error(`Set a non-empty projectDir in ${configPath}`);
}

const projectDir = path.resolve(repo, config.projectDir);
if (!existsSync(projectDir)) throw new Error(`FTC project folder does not exist: ${projectDir}`);
const wrapper = path.join(projectDir, process.platform === 'win32' ? 'gradlew.bat' : 'gradlew');
if (!existsSync(wrapper)) throw new Error(`Gradle wrapper not found: ${wrapper}`);
const gradleTask = config.gradleTask ?? ':TeamCode:testDebugUnitTest';
const bridgeTest = config.bridgeTest ?? 'org.firstinspires.ftc.teamcode.simulator.JvmTeleopBridgeServerTest';
if (typeof gradleTask !== 'string' || !gradleTask.trim()) throw new Error('gradleTask must be a non-empty string');
if (typeof bridgeTest !== 'string' || !bridgeTest.trim()) throw new Error('bridgeTest must be a non-empty string');

console.log(`Starting the JVM TeleOp bridge from ${projectDir}. Stop it with Ctrl+C.`);
const result = spawnSync(wrapper, [
  '--project-dir', projectDir,
  gradleTask,
  '--tests', bridgeTest,
  '--console=plain',
], { cwd: projectDir, stdio: 'inherit', shell: process.platform === 'win32' });

if (result.error) throw result.error;
if (result.status !== 0) process.exit(result.status ?? 1);
