// Static build: assemble dist/ from src/ and public/. No bundler needed;
// the app ships as native ES modules so it works from any static file server.
import { cpSync, mkdirSync, rmSync, existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const root = path.dirname(path.dirname(fileURLToPath(import.meta.url)));
const dist = path.join(root, 'dist');

rmSync(dist, { recursive: true, force: true });
mkdirSync(dist, { recursive: true });
cpSync(path.join(root, 'src'), dist, { recursive: true });
cpSync(path.join(root, 'public'), dist, { recursive: true });

if (!existsSync(path.join(dist, 'index.html'))) {
  console.error('build failed: dist/index.html missing');
  process.exit(1);
}
console.log('build ok -> dist/');
