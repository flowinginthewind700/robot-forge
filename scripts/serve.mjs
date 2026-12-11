// Minimal static file server for local development (`npm run dev`).
// Serves src/ + public/ merged, or dist/ with --dist.
import http from 'node:http';
import { readFile, stat } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const root = path.dirname(path.dirname(fileURLToPath(import.meta.url)));
const useDist = process.argv.includes('--dist');
const roots = useDist ? [path.join(root, 'dist')] : [path.join(root, 'src'), path.join(root, 'public')];
const port = Number(process.env.PORT || 8080);

const MIME = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8', '.json': 'application/json', '.wasm': 'application/wasm',
  '.woff2': 'font/woff2', '.woff': 'font/woff', '.ttf': 'font/ttf', '.png': 'image/png', '.svg': 'image/svg+xml', '.ico': 'image/x-icon'
};

const server = http.createServer(async (req, res) => {
  try {
    const url = decodeURIComponent(new URL(req.url, 'http://x').pathname);
    const rel = url === '/' ? 'index.html' : url.replace(/^\/+/, '');
    for (const base of roots) {
      const file = path.join(base, rel);
      if (!file.startsWith(base)) continue;
      try {
        const s = await stat(file);
        if (!s.isFile()) continue;
        const body = await readFile(file);
        res.writeHead(200, { 'content-type': MIME[path.extname(file)] || 'application/octet-stream', 'cache-control': 'no-store' });
        res.end(body);
        return;
      } catch { /* try next root */ }
    }
    res.writeHead(404); res.end('not found');
  } catch (e) {
    res.writeHead(500); res.end(String(e));
  }
});
server.listen(port, () => console.log(`serving on http://localhost:${port}/`));
