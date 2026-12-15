#!/usr/bin/env node
/*
  make-pdf.mjs - print the whole manual (docs/#/print, see print.js) to a PDF.

  Usage:  node docs/tools/make-pdf.mjs [output.pdf]

  The default output is docs/vscp-smart-han-port-interface.pdf, which git
  ignores: the published PDF is made by the "PDF manual" workflow
  (.github/workflows/docs-pdf.yml) and put on the docs-latest release.

  Needs Node 22 or later (built-in WebSocket) and Google Chrome or Chromium
  (set CHROME=/path/to/chrome if it is not found). The docs folder is served
  on a local port, so the PDF shows the files as they are on disk. docsify
  and its plugins load from their CDNs, so an internet connection is needed.

  The PDF has a cover page, a table of contents, page numbers, bookmarks
  (one per heading) and working links between the pages.

  This file is part of the VSCP Smart HAN port interface documentation.
  Copyright (C) 2026 Ake Hedman, the VSCP project <info@vscp.org>
  MIT license.
*/

import { spawn, execFileSync } from 'node:child_process';
import { createServer } from 'node:http';
import { mkdtempSync, readFileSync, rmSync, statSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, extname, join, normalize, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const DOCS = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const OUT = resolve(process.argv[2] || join(DOCS, 'vscp-smart-han-port-interface.pdf'));
const TIMEOUT_MS = 120000;

const TYPES = {
  '.html': 'text/html; charset=utf-8', '.md': 'text/markdown; charset=utf-8', '.js': 'text/javascript',
  '.css': 'text/css', '.png': 'image/png', '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.svg': 'image/svg+xml',
  '.gif': 'image/gif', '.xml': 'text/xml', '.pdf': 'application/pdf', '.txt': 'text/plain; charset=utf-8',
};

function findChrome() {
  if (process.env.CHROME) return process.env.CHROME;
  for (const name of ['google-chrome', 'google-chrome-stable', 'chromium', 'chromium-browser', 'chrome']) {
    try {
      return execFileSync('which', [name], { encoding: 'utf8' }).trim();
    } catch { /* next */ }
  }
  throw new Error('Chrome not found. Set CHROME=/path/to/chrome');
}

// Static file server for the docs folder
function serve() {
  const server = createServer((req, res) => {
    const path = decodeURIComponent(new URL(req.url, 'http://x').pathname);
    let file = normalize(join(DOCS, path));
    if (!file.startsWith(DOCS)) {
      res.writeHead(403).end();
      return;
    }
    try {
      if (statSync(file).isDirectory()) file = join(file, 'index.html');
      const body = readFileSync(file);
      res.writeHead(200, { 'Content-Type': TYPES[extname(file).toLowerCase()] || 'application/octet-stream' });
      res.end(body);
    } catch {
      res.writeHead(404).end('Not found');
    }
  });
  return new Promise((ok) => server.listen(0, '127.0.0.1', () => ok(server)));
}

// Start Chrome and return its DevTools port. Chrome writes the port it picked
// to DevToolsActivePort in the profile folder (newer versions no longer
// print it).
function startChrome(profile) {
  const args = [
    '--headless=new', '--disable-gpu', '--no-first-run', '--no-default-browser-check',
    '--remote-debugging-port=0', `--user-data-dir=${profile}`,
  ];
  // CI runners (Ubuntu 24.04) block the user namespaces Chrome's sandbox needs
  if (process.env.CI) args.push('--no-sandbox');
  const chrome = spawn(findChrome(), [...args, 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] });
  let err = '';
  let exited = null;
  chrome.stderr.on('data', (d) => { err += d; });
  chrome.on('exit', (code) => { exited = code; });
  return (async () => {
    const start = Date.now();
    for (;;) {
      try {
        const port = Number(readFileSync(join(profile, 'DevToolsActivePort'), 'utf8').split('\n')[0]);
        if (port > 0) return { chrome, port };
      } catch { /* not yet */ }
      if (exited !== null) throw new Error(`Chrome exited (${exited}):\n${err}`);
      if (Date.now() - start > 30000) {
        chrome.kill();
        throw new Error('Chrome did not start:\n' + err);
      }
      await sleep(200);
    }
  })();
}

// Minimal DevTools protocol client
function connect(url) {
  const ws = new WebSocket(url);
  let id = 0;
  const pending = new Map();
  const listeners = [];
  ws.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.id && pending.has(msg.id)) {
      const { ok, fail } = pending.get(msg.id);
      pending.delete(msg.id);
      msg.error ? fail(new Error(msg.error.message)) : ok(msg.result);
    }
    else if (msg.method) {
      listeners.forEach((l) => l(msg));
    }
  };
  const send = (method, params = {}) => new Promise((ok, fail) => {
    pending.set(++id, { ok, fail });
    ws.send(JSON.stringify({ id, method, params }));
  });
  return new Promise((ok, fail) => {
    ws.onopen = () => ok({ send, on: (l) => listeners.push(l), close: () => ws.close() });
    ws.onerror = () => fail(new Error('Cannot connect to Chrome'));
  });
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function main() {
  const server = await serve();
  const site = `http://127.0.0.1:${server.address().port}/`;
  const profile = mkdtempSync(join(tmpdir(), 'make-pdf-'));
  let chrome;
  try {
    const started = await startChrome(profile);
    chrome = started.chrome;
    const list = await (await fetch(`http://127.0.0.1:${started.port}/json/list`)).json();
    const target = list.find((t) => t.type === 'page');
    const cdp = await connect(target.webSocketDebuggerUrl);

    const warnings = [];
    cdp.on((msg) => {
      if (msg.method === 'Runtime.consoleAPICalled' && ['warning', 'error'].includes(msg.params.type)) {
        warnings.push(msg.params.args.map((a) => a.value ?? a.description ?? '').join(' '));
      }
    });
    await cdp.send('Runtime.enable');
    await cdp.send('Page.enable');
    // The light theme, whatever the reader last chose
    await cdp.send('Page.addScriptToEvaluateOnNewDocument', {
      source: "try { localStorage.setItem('DARK_LIGHT_THEME', 'light'); } catch (e) {}",
    });
    await cdp.send('Emulation.setDeviceMetricsOverride', { width: 1100, height: 1400, deviceScaleFactor: 1, mobile: false });
    await cdp.send('Page.navigate', { url: site + '#/print' });

    const start = Date.now();
    for (;;) {
      const r = await cdp.send('Runtime.evaluate', { expression: 'window.__printReady === true', returnByValue: true });
      if (r.result.value) break;
      if (Date.now() - start > TIMEOUT_MS) throw new Error('The print view did not finish loading');
      await sleep(500);
    }
    await sleep(1000); // Let the theme and fonts settle

    const title = 'VSCP Smart HAN port interface';
    const small = 'font-size:8px;color:#777;width:100%;padding:0 14mm;font-family:sans-serif;';
    const pdf = await cdp.send('Page.printToPDF', {
      printBackground: true,
      preferCSSPageSize: true,
      displayHeaderFooter: true,
      headerTemplate: `<div style="${small}text-align:right;">${title}</div>`,
      footerTemplate: `<div style="${small}text-align:center;"><span class="pageNumber"></span> / <span class="totalPages"></span></div>`,
      generateDocumentOutline: true,
      generateTaggedPDF: true,
      transferMode: 'ReturnAsStream', // A large PDF in one message does not arrive
    });
    const chunks = [];
    for (;;) {
      const r = await cdp.send('IO.read', { handle: pdf.stream, size: 1 << 20 });
      chunks.push(Buffer.from(r.data, r.base64Encoded ? 'base64' : 'latin1'));
      if (r.eof) break;
    }
    await cdp.send('IO.close', { handle: pdf.stream });
    const data = Buffer.concat(chunks);
    writeFileSync(OUT, data);
    cdp.close();

    const pages = (data.toString('latin1').match(/\/Type\s*\/Page[^s]/g) || []).length;
    console.log(`Wrote ${OUT} (${pages} pages, ${Math.round(statSync(OUT).size / 1024)} KB)`);
    if (warnings.length) {
      console.log('Warnings from the page:');
      warnings.forEach((w) => console.log('  ' + w));
    }
  }
  finally {
    if (chrome) chrome.kill();
    server.close();
    await sleep(300);
    rmSync(profile, { recursive: true, force: true });
  }
}

main().catch((e) => {
  console.error('make-pdf: ' + e.message);
  process.exit(1);
});
