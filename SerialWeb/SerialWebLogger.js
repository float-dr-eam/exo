// Local companion for SerialWeb.html. Uses only Node.js built-in modules.
// Serve the page from localhost so Web Serial and a durable log can coexist.
const http = require('node:http');
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const { StringDecoder } = require('node:string_decoder');
const { spawn } = require('node:child_process');

const HOST = '127.0.0.1';
const PORT = Number(process.env.SERIALWEB_PORT) || 39043;
const TOOL_DIR = __dirname;
const ROOT = path.resolve(TOOL_DIR, '..');
const LOG_DIR = path.resolve(ROOT, process.env.SERIALWEB_LOG_DIR || 'logs');
const relativeLogDir = path.relative(ROOT, LOG_DIR);
if (!relativeLogDir || relativeLogDir.startsWith('..') || path.isAbsolute(relativeLogDir)) {
  throw new Error('SERIALWEB_LOG_DIR must be a subdirectory of this project.');
}
fs.mkdirSync(LOG_DIR, { recursive: true });

const TOKEN = crypto.randomBytes(24).toString('hex');
const sessions = new Map();
const MAX_CHUNK_BYTES = 1024 * 1024;
const MAX_UNTERMINATED_CHARS = 4096;

function formatHostTime(timestamp) {
  const date = new Date(Number.isFinite(timestamp) ? timestamp : Date.now());
  const clock = [date.getHours(), date.getMinutes(), date.getSeconds()]
    .map((value) => String(value).padStart(2, '0')).join(':');
  return `${clock}.${String(date.getMilliseconds()).padStart(3, '0')}`;
}

function timedTextFromChunk(session, bytes, timestamp, final = false) {
  session.pendingText += final ? session.decoder.end() : session.decoder.write(bytes);
  session.lastTimestamp = timestamp;
  const lines = [];
  while (session.pendingText.length) {
    const cr = session.pendingText.indexOf('\r');
    const lf = session.pendingText.indexOf('\n');
    const end = cr < 0 ? lf : lf < 0 ? cr : Math.min(cr, lf);
    if (end < 0 || (!final && cr === end && end === session.pendingText.length - 1)) break;
    const width = session.pendingText[end] === '\r' && session.pendingText[end + 1] === '\n' ? 2 : 1;
    lines.push(`${formatHostTime(timestamp)} > ${session.pendingText.slice(0, end)}\n`);
    session.pendingText = session.pendingText.slice(end + width);
  }
  while (session.pendingText.length > MAX_UNTERMINATED_CHARS) {
    lines.push(`${formatHostTime(timestamp)} > ${session.pendingText.slice(0, MAX_UNTERMINATED_CHARS)} [partial]\n`);
    session.pendingText = session.pendingText.slice(MAX_UNTERMINATED_CHARS);
  }
  if (final && session.pendingText.length) {
    lines.push(`${formatHostTime(timestamp)} > ${session.pendingText}\n`);
    session.pendingText = '';
  }
  session.timedLines += lines.length;
  return lines.join('');
}

function sendJson(res, status, payload) {
  res.writeHead(status, {
    'Content-Type': 'application/json; charset=utf-8',
    'Cache-Control': 'no-store',
    'X-Content-Type-Options': 'nosniff'
  });
  res.end(JSON.stringify(payload));
}

async function readBody(req) {
  const chunks = [];
  let size = 0;
  for await (const chunk of req) {
    size += chunk.length;
    if (size > MAX_CHUNK_BYTES) {
      const error = new Error('Serial chunk exceeds 1 MiB.');
      error.status = 413;
      throw error;
    }
    chunks.push(chunk);
  }
  return Buffer.concat(chunks, size);
}

function logFilename(profile) {
  const now = new Date();
  const date = [now.getFullYear(), now.getMonth() + 1, now.getDate()]
    .map((value, index) => index ? String(value).padStart(2, '0') : String(value)).join('');
  const time = [now.getHours(), now.getMinutes(), now.getSeconds()]
    .map((value) => String(value).padStart(2, '0')).join('');
  return `serial_rx_${date}_${time}_${profile}_${crypto.randomBytes(2).toString('hex')}.log`;
}

const server = http.createServer(async (req, res) => {
  try {
    const url = new URL(req.url, `http://${HOST}:${PORT}`);
    if (req.method === 'GET' && url.pathname === '/') {
      const html = await fs.promises.readFile(path.join(TOOL_DIR, 'SerialWeb.html'), 'utf8');
      const served = html.replace('<head>', `<head>\n<script>window.__serialWebLoggerToken=${JSON.stringify(TOKEN)};</script>`);
      res.writeHead(200, {
        'Content-Type': 'text/html; charset=utf-8',
        'Cache-Control': 'no-store',
        'X-Content-Type-Options': 'nosniff'
      });
      res.end(served);
      return;
    }
    if (!url.pathname.startsWith('/api/log/')) {
      sendJson(res, 404, { error: 'Not found.' });
      return;
    }
    const allowedOrigin = `http://${HOST}:${PORT}`;
    if (req.method !== 'POST' || (req.headers.origin && req.headers.origin !== allowedOrigin)
      || req.headers['x-serialweb-token'] !== TOKEN) {
      sendJson(res, 403, { error: 'This logger only accepts requests from its own page.' });
      return;
    }
    if (url.pathname === '/api/log/start') {
      if (sessions.size >= 4) {
        sendJson(res, 429, { error: 'Too many open log sessions. Restart the logger to clear them.' });
        return;
      }
      const profile = req.headers['x-serialweb-profile'] === 'B' ? 'B' : 'A';
      const name = logFilename(profile);
      const file = path.join(LOG_DIR, name);
      const handle = await fs.promises.open(file, 'wx');
      await handle.close();
      const sessionId = crypto.randomBytes(24).toString('hex');
      sessions.set(sessionId, {
        file, name, profile, bytes: 0, timedLines: 0,
        decoder: new StringDecoder('utf8'), pendingText: '', lastTimestamp: Date.now(),
        queue: Promise.resolve()
      });
      sendJson(res, 200, { sessionId, name, profile, directory: relativeLogDir.replaceAll('\\', '/') });
      return;
    }
    const sessionId = req.headers['x-serialweb-session'];
    const session = typeof sessionId === 'string' ? sessions.get(sessionId) : null;
    if (!session) {
      sendJson(res, 404, { error: 'Log session not found. Start a new recording.' });
      return;
    }
    if (url.pathname === '/api/log/append') {
      const bytes = await readBody(req);
      const headerTime = Number(req.headers['x-serialweb-time']);
      const timestamp = Number.isFinite(headerTime) && headerTime > 0 ? headerTime : Date.now();
      const task = session.queue.then(async () => {
        const timedText = timedTextFromChunk(session, bytes, timestamp);
        if (timedText) await fs.promises.appendFile(session.file, timedText, 'utf8');
        session.bytes += bytes.length;
      });
      session.queue = task;
      await task;
      sendJson(res, 200, { bytes: session.bytes });
      return;
    }
    if (url.pathname === '/api/log/stop') {
      await session.queue;
      const tail = timedTextFromChunk(session, Buffer.alloc(0), session.lastTimestamp, true);
      if (tail) await fs.promises.appendFile(session.file, tail, 'utf8');
      sessions.delete(sessionId);
      sendJson(res, 200, { name: session.name, profile: session.profile, bytes: session.bytes, timedLines: session.timedLines });
      return;
    }
    sendJson(res, 404, { error: 'Not found.' });
  } catch (error) {
    console.error('SerialWeb logger:', error);
    sendJson(res, error.status || 500, { error: error.message || String(error) });
  }
});

server.on('error', (error) => {
  console.error(`Cannot start SerialWeb logger on ${HOST}:${PORT}:`, error.message);
  process.exitCode = 1;
});
server.listen(PORT, HOST, () => {
  const address = `http://${HOST}:${PORT}/`;
  console.log(`SerialWeb: ${address}`);
  console.log(`RX logs: ${LOG_DIR}`);
  console.log('Keep this process running while collecting data. Press Ctrl+C to stop it.');
  if (process.platform === 'win32' && process.env.SERIALWEB_NO_BROWSER !== '1') {
    const opener = spawn('cmd.exe', ['/d', '/c', 'start', '', address], {
      detached: true, stdio: 'ignore', windowsHide: true
    });
    opener.on('error', (error) => console.warn(`Could not open browser automatically: ${error.message}`));
    opener.unref();
  }
});
