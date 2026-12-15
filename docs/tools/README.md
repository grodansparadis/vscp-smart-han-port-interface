# Docs tools

## make-pdf.mjs: the PDF manual

The PDF manual is made from the docs pages by the **PDF manual** workflow
(`.github/workflows/docs-pdf.yml`) each time something under `docs/` changes
on main. You can also start it by hand on the Actions tab (*Run workflow*).
It:

- keeps the PDF with the run as the artifact `pdf-manual`, and
- puts it on the release `docs-latest`, replacing the file there, so readers
  always find the latest at the same link:
  <https://github.com/grodansparadis/vscp-smart-han-port-interface/releases/download/docs-latest/vscp-smart-han-port-interface.pdf>

Nothing is committed: the PDF is not kept in the repository.

To look at the PDF before you push, make it locally:

```bash
node docs/tools/make-pdf.mjs
```

This writes `docs/vscp-smart-han-port-interface.pdf` (ignored by git).

You need Node 22 or later and Google Chrome or Chromium (set
`CHROME=/path/to/chrome` if it is not found). The script serves the `docs`
folder on a local port, opens the print view (`#/print`) in headless Chrome,
waits until it has loaded, and prints it on A4. docsify loads from its CDN,
so you need an internet connection. It takes a few seconds.

The PDF has a cover page, a table of contents, page numbers, a bookmark for
each chapter, and working links between the pages. The script lists any link
whose target heading it could not find.

## How the print view works

`docs/print.js` is a docsify plugin. On `#/print` it fetches every page listed
in `_sidebar.md`, in that order, and shows them as one page:

- Links to other pages (`page.md`, `page.md#heading`) become links inside the
  one page.
- Other relative links (pictures, files) point to the web site, `../` links
  to the GitHub repository.
- The copyright text is shown once, at the end.

`docs/print.css` gives the paper layout: no sidebar, light colours, each page
of the manual on a new sheet, wrapped code. The same view works for printing
from the browser: open **Whole manual (print)** in the sidebar and use Print
(Ctrl+P), *Save as PDF*.

A new page shows up in the PDF when it is added to `_sidebar.md`.
