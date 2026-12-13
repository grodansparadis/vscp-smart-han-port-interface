const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

class Element {
  constructor(tag) {
    this.tag = tag;
    this.children = [];
    this.listeners = {};
  }
  appendChild(child) { this.children.push(child); }
  replaceChildren() { this.children = []; }
  addEventListener(name, callback) { this.listeners[name] = callback; }
  querySelectorAll(tag) {
    return this.children.flatMap(child => [
      ...(child.tag === tag ? [child] : []),
      ...child.querySelectorAll(tag)
    ]);
  }
}

async function main() {
  const elements = {
    'tf-lists': new Element('div'),
    'tf-message': new Element('p'),
    'tf-save': new Element('button')
  };
  let posted;
  const document = {
    getElementById: id => elements[id],
    createElement: tag => new Element(tag)
  };
  const fetch = async (url, options) => {
    if (url === '/txfilters.json') {
      return {ok: true, json: async () => ({udp: [], multicast: [], ws1: [], ws2: []})};
    }
    assert.equal(url, '/docfgtxfilters');
    posted = JSON.parse(options.body);
    return {ok: true, json: async () => ({ok: true})};
  };
  const html = fs.readFileSync(path.join(__dirname, '../main/web/txfilter-body.html'), 'utf8');
  const script = html.match(/<script>([\s\S]*?)<\/script>/)[1];
  vm.runInNewContext(script, {document, fetch, JSON, Number, String, Error});
  await new Promise(resolve => setImmediate(resolve));

  const lists = elements['tf-lists'];
  assert.equal(lists.children.length, 4);
  let udp = lists.children[0];
  udp.children.at(-1).onclick();
  udp = lists.children[0];
  const fields = udp.children[1].children[0].children;
  const classInput = fields[1].children[0];
  classInput.value = '10';
  classInput.listeners.input();
  const typeInput = fields[2].children[0];
  typeInput.value = '6';
  typeInput.listeners.input();
  await elements['tf-save'].onclick();
  assert.equal(posted.udp[0].filter[1], 10);
  assert.equal(posted.udp[0].filter[2], 6);
  assert.equal(posted.udp[0].mask[1], 65535);
  assert.equal(posted.multicast.length, 0);
  assert.equal(elements['tf-message'].textContent, 'Filters saved and applied.');

  udp = lists.children[0];
  const invalid = udp.children[1].children[0].children[0].children[0];
  invalid.value = '8';
  invalid.listeners.input();
  posted = undefined;
  await elements['tf-save'].onclick();
  assert.equal(posted, undefined);
  assert.match(elements['tf-message'].textContent, /invalid filter number/);

  for (let i = 1; i < 8; i++) lists.children[0].children.at(-1).onclick();
  assert.equal(lists.children[0].children.at(-1).disabled, true);
  lists.children[0].children[1].children[1].onclick();
  assert.equal(lists.children[0].children.at(-1).disabled, false);
  console.log('txfilter UI tests passed');
}

main().catch(error => { console.error(error); process.exitCode = 1; });
