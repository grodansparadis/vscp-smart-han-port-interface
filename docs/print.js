/*
  print.js - the whole manual on one page, for printing and the PDF manual.

  Docsify plugin. On the route #/print it replaces the stub print.md with all
  pages listed in _sidebar.md, in sidebar order, behind a cover page and a
  table of contents:

    - Links to other pages (page.md, page.md#anchor) and in-page anchors
      become links inside the one page, so they also work in the PDF.
    - Every heading gets the id "p-<page>--<anchor>", the anchor docsify
      gives it on its own page, so the links above find it.
    - Other relative links (pictures, files) become links to the web site,
      ../ links to the GitHub repository.
    - The copyright include is shown once, at the end, not after each page.

  When the page is ready (pictures loaded) window.__printReady is true.
  docs/tools/make-pdf.mjs waits for that and prints the page to a PDF.

  This file is part of the VSCP Smart HAN port interface documentation.
  Copyright (C) 2026 Ake Hedman, the VSCP project <info@vscp.org>
  MIT license.
*/
(function () {
  'use strict';

  var SITE = 'https://grodansparadis.github.io/vscp-smart-han-port-interface/';
  var REPO = 'https://github.com/grodansparadis/vscp-smart-han-port-interface/blob/main/';
  var TITLE = 'VSCP Smart HAN port interface';
  var PDF = 'https://github.com/grodansparadis/vscp-smart-han-port-interface/releases/download/docs-latest/vscp-smart-han-port-interface.pdf';
  var LINK = 'printlink:'; // Marks rewritten links until the page is rendered

  function isPrint(vm) {
    return vm.route && /^\/(\.\/)?print(\.md)?\/?$/.test(vm.route.path); // #/print, #/./print (sidebar)
  }

  function get(url) {
    return fetch(url, { cache: 'no-cache' }).then(function (r) {
      if (!r.ok) throw new Error(url + ': HTTP ' + r.status);
      return r.text();
    });
  }

  // Pages in sidebar order: [{ page: 'power-sensing', title: 'Power sensing' }]
  function sidebarPages(md) {
    var out = [], seen = {};
    md.replace(/\[([^\]]+)\]\((?:\.\/)?([\w-]+)(?:\.md)?\)/g, function (m, title, page) {
      if (!seen[page] && page !== 'print') {
        seen[page] = true;
        out.push({ page: page, title: title });
      }
      return m;
    });
    return out;
  }

  // ${/var/name} values from variables.xml
  function variables(xml) {
    var vars = {};
    xml.replace(/<([\w-]+)>([^<]*)<\/\1>/g, function (m, k, v) {
      vars[k] = v.trim();
      return m;
    });
    return vars;
  }

  function setVars(md, vars) {
    return md.replace(/\$\{\/var\/([\w-]+)\}/g, function (m, k) {
      return k in vars ? vars[k] : m;
    });
  }

  // Rewrite one page's markdown for the combined page
  function preparePage(md, page, known, vars) {
    md = setVars(md, vars);
    // The copyright include goes once at the end
    md = md.replace(/^\[[^\]]*\]\(\.?\/?bottom-copyright\.md\s+':include'\)\s*$/gm, '');
    // Text before the page's first heading is web-only (version line, links)
    var h1 = md.search(/^# /m);
    if (h1 > 0) md = md.slice(h1);

    // Links outside code blocks. Code spans and blocks are left as they are.
    var parts = md.split(/(```[\s\S]*?```|`[^`\n]*`)/);
    for (var i = 0; i < parts.length; i += 2) {
      parts[i] = parts[i]
        // page.md, page.md#anchor, ./page, README
        .replace(/\]\((?:\.\/)?([\w-]+)(?:\.md)?(?:#([^)\s]*))?(\s+(?:'[^']*'|"[^"]*"))?\)/g,
          function (m, target, anchor, title) {
            if (!known[target]) return m;
            return '](' + LINK + 'p-' + target + (anchor ? '--' + anchor : '') + ')';
          })
        // #anchor on the same page
        .replace(/\]\(#([^)\s]+)\)/g, function (m, anchor) {
          return '](' + LINK + 'p-' + page + '--' + anchor + ')';
        });
    }
    md = parts.join('');

    return '\n\n<div class="print-chapter" id="p-' + page + '" data-page="' + page + '"></div>\n\n' + md + '\n';
  }

  function build(vm) {
    var vars;
    return Promise.all([get('_sidebar.md'), get('variables.xml').catch(function () { return ''; }),
                        get('bottom-copyright.md').catch(function () { return ''; })])
      .then(function (r) {
        var pages = sidebarPages(r[0]);
        var known = {};
        pages.forEach(function (p) { known[p.page] = true; });
        vars = variables(r[1]);
        var footer = setVars(r[2], vars);
        return Promise.all(pages.map(function (p) { return get(p.page + '.md'); })).then(function (mds) {
          var now = new Date();
          var cover =
            '<div class="print-cover">\n' +
            '<img src="images/logo_400.png" alt="VSCP logo">\n' +
            '<p class="print-cover-title">' + TITLE + '</p>\n' +
            '<p class="print-cover-sub">Manual. Read your electricity meter\'s HAN/P1 port and publish it with VSCP.</p>\n' +
            '<p class="print-cover-meta">Document version ' + (vars['document-version'] || '') +
            '<br>Printed ' + now.toISOString().slice(0, 10) +
            '<br>Latest version: <a href="' + SITE + '">' + SITE.replace(/^https:\/\//, '').replace(/\/$/, '') + '</a></p>\n' +
            '</div>\n\n' +
            '<div class="print-hint">This is the whole manual on one page. Use the browser\'s Print command ' +
            '(Ctrl+P) and choose <i>Save as PDF</i>, or download the ready-made ' +
            '<a href="' + PDF + '" target="_blank">PDF manual</a>.</div>\n\n' +
            '<div class="print-toc-page"><p class="print-toc-title">Contents</p><div id="print-toc"></div></div>\n';
          var body = pages.map(function (p, i) { return preparePage(mds[i], p.page, known, vars); }).join('\n');
          return cover + body + '\n\n<div class="print-end">\n\n' + footer + '\n\n</div>\n';
        });
      });
  }

  function slugger() {
    var D = window.Docsify;
    if (D && D.slugify && D.slugify.clear) {
      return { slug: D.slugify, clear: D.slugify.clear };
    }
    // Same rules as docsify's slugify
    var cache = {};
    return {
      clear: function () { cache = {}; },
      slug: function (str) {
        var s = str.trim().replace(/[A-Z]+/g, function (c) { return c.toLowerCase(); })
          .replace(/<[^>]+>/g, '')
          .replace(/[ -⁯⸀-⹿\\'!"#$%&()*+,./:;<=>?@[\]^`{|}~]/g, '')
          .replace(/\s/g, '-').replace(/-+/g, '-').replace(/^(\d)/, '_$1');
        var n = Object.prototype.hasOwnProperty.call(cache, s) ? cache[s] + 1 : 0;
        cache[s] = n;
        return n ? s + '-' + n : s;
      }
    };
  }

  // Ids, links and the table of contents, after docsify has rendered the page
  function finish() {
    var root = document.querySelector('.markdown-section');
    if (!root) return;
    var sl = slugger(), page = '', toc = [], chapter = null;

    Array.prototype.forEach.call(root.querySelectorAll('.print-chapter, h1, h2, h3, h4, h5, h6'), function (el) {
      if (el.classList.contains('print-chapter')) {
        page = el.dataset.page;
        sl.clear();
        chapter = null;
        return;
      }
      if (!page) return;
      var text = el.textContent;
      var id = 'p-' + page + '--' + sl.slug(text);
      el.id = id;
      var a = el.querySelector('a.anchor');
      if (a) {
        a.setAttribute('href', '#' + id);
        a.removeAttribute('data-id');
      }
      if (el.tagName === 'H1' && !chapter) {
        chapter = { id: 'p-' + page, text: text, subs: [] };
        toc.push(chapter);
      }
      else if (el.tagName === 'H2' && chapter) {
        chapter.subs.push({ id: id, text: text });
      }
    });

    Array.prototype.forEach.call(root.querySelectorAll('a[href]'), function (a) {
      var href = a.getAttribute('href');
      if (href.indexOf(LINK) === 0) {
        a.setAttribute('href', '#' + href.slice(LINK.length));
        a.removeAttribute('target');
        a.removeAttribute('rel');
      }
      else if (/^\.\.\//.test(href)) {
        a.setAttribute('href', REPO + href.replace(/^(\.\.\/)+/, ''));
      }
      else if (!/^([a-z][\w+.-]*:|#|\/\/)/i.test(href)) {
        a.setAttribute('href', new URL(href.replace(/^\.\//, ''), SITE).href);
      }
    });

    // Links whose target is missing are left as text
    Array.prototype.forEach.call(root.querySelectorAll('a[href^="#p-"]'), function (a) {
      if (!document.getElementById(a.getAttribute('href').slice(1))) {
        console.warn('print: no target for', a.getAttribute('href'));
        a.classList.add('print-broken');
      }
    });

    var box = document.getElementById('print-toc');
    if (box) {
      var ol = document.createElement('ol');
      toc.forEach(function (c) {
        var li = document.createElement('li'), a = document.createElement('a');
        a.href = '#' + c.id;
        a.textContent = c.text;
        li.appendChild(a);
        if (c.subs.length) {
          var sub = document.createElement('ul');
          c.subs.forEach(function (s) {
            var sli = document.createElement('li'), sa = document.createElement('a');
            sa.href = '#' + s.id;
            sa.textContent = s.text;
            sli.appendChild(sa);
            sub.appendChild(sli);
          });
          li.appendChild(sub);
        }
        ol.appendChild(li);
      });
      box.appendChild(ol);
    }

    // On screen the hash is docsify's route: scroll to the target instead
    root.addEventListener('click', function (ev) {
      var a = ev.target.closest && ev.target.closest('a[href^="#p-"]');
      if (!a) return;
      var el = document.getElementById(a.getAttribute('href').slice(1));
      if (el) {
        ev.preventDefault();
        el.scrollIntoView({ behavior: 'smooth', block: 'start' });
      }
    });

    // Ready when every picture has loaded (or failed)
    var imgs = Array.prototype.slice.call(root.querySelectorAll('img'));
    Promise.all(imgs.map(function (img) {
      img.loading = 'eager';
      return img.complete ? null : new Promise(function (res) { img.onload = img.onerror = res; });
    })).then(function () { window.__printReady = true; });
  }

  function plugin(hook, vm) {
    hook.beforeEach(function (content, next) {
      document.body.classList.toggle('print-view', isPrint(vm));
      if (!isPrint(vm)) {
        next(content);
        return;
      }
      window.__printReady = false;
      build(vm).then(next, function (e) {
        next('# Print view\n\nCould not build the print view: ' + e.message);
      });
    });
    hook.doneEach(function () {
      if (isPrint(vm)) finish();
    });
  }

  window.$docsify = window.$docsify || {};
  window.$docsify.plugins = [plugin].concat(window.$docsify.plugins || []);
})();
