// Shared page template for the Apex Sensor Models Cookbook.
// Web HTML uses Shiroa's built-in dark-default Starlight theme (@preview/shiroa-starlight:0.4.0).
// PDF builds use Typst's default fonts and sizes (Libertinus Serif 11pt, DejaVu Sans Mono).

#import "@preview/shiroa:0.4.0": (
  get-page-width,
  is-html-target,
  is-pdf-target,
  is-web-target,
  plain-text,
  shiroa-sys-target,
  templates,
)
#import templates: *

#let page-width = get-page-width()
#let is-html-target = is-html-target()
#let is-pdf-target = is-pdf-target()
#let is-web-target = is-web-target()
#let sys-is-html-target = ("html" in dictionary(std))

#let themes = theme-box-styles-from(toml("theme-style.toml"), read: it => read(it))
#let (
  default-theme: (
    style: theme-style,
    is-dark: is-dark-theme,
    is-light: is-light-theme,
    main-color: main-color,
    dash-color: dash-color,
    code-extra-colors: code-extra-colors,
  ),
) = themes
#let theme-box = theme-box.with(themes: themes)

#let list-indent = 0.7em

#let _border-muted = luma(205)
#let _code-bg = rgb("#f4f5f7")
#let _code-fg = main-color

#let SE = math.op("SE")
#let SO = math.op("SO")
#let Sim = math.op("Sim")
#let SGal = math.op("SGal")
#let Exp = math.op("Exp")
#let Log = math.op("Log")
#let Ad = math.op("Ad")
#let diag = math.op("diag")
#let tr = math.op("tr")
#let atan2 = math.op("atan2")
#let argmin = math.op("argmin", limits: true)
#let argmax = math.op("argmax", limits: true)
#let sign = math.op("sign")
#let vecop = math.op("vec")
#let norm(x) = $lr(‖ #x ‖)$

#let _apx-box(kind, accent, title, body) = context if shiroa-sys-target() == "html" {
  html.elem("div", attrs: (class: "apx " + kind), {
    if title != none {
      html.elem("span", attrs: (class: "apx-title"), title)
    }
    body
  })
} else {
  let fill-color = accent.transparentize(91%)
  block(
    width: 100%,
    breakable: true,
    radius: 4pt,
    stroke: (left: 3.5pt + accent, rest: 0.6pt + _border-muted),
    fill: fill-color,
    inset: (x: 11pt, y: 8pt),
    below: 0.9em,
    above: 0.9em,
    [
      #if title != none [
        #block(below: 0.4em)[
          #text(weight: "semibold", fill: accent, size: 0.95em)[#smallcaps(title)]
        ]
      ]
      #body
    ],
  )
}

#let apx-note(title: none, body) = _apx-box("apx-note", rgb("#1d4ed8"), title, body)
#let apx-example(title: none, body) = _apx-box("apx-example", rgb("#15803d"), title, body)
#let apx-paper(title: none, body) = _apx-box("apx-paper", rgb("#7c3aed"), title, body)
#let apx-warning(title: none, body) = _apx-box("apx-warning", rgb("#b91c1c"), title, body)
#let apx-derive(title: none, body) = _apx-box("apx-derive", rgb("#2f6f8f"), title, body)
#let apx-check(title: none, body) = _apx-box("apx-check", rgb("#b45309"), title, body)

#let apx-table(title: none, body) = context if shiroa-sys-target() == "html" {
  html.elem("div", attrs: (class: "apx-table"), {
    if title != none {
      html.elem("span", attrs: (class: "apx-title"), title)
    }
    body
  })
} else {
  block(width: 100%, above: 0.9em, below: 0.9em)[
    #if title != none [
      #block(below: 0.45em, sticky: true)[
        #text(weight: "semibold", size: 0.92em, fill: main-color)[#smallcaps(title)]
      ]
    ]
    #body
  ]
}

#let apx-symbols(title: none, body) = apx-table(title: title, body)

#let apx-figure(path, caption: none, width: 100%) = context if shiroa-sys-target() == "html" {
  html.elem("figure", attrs: (class: "apx-figure"), {
    html.frame(image(path, width: 640pt))
    if caption != none {
      html.elem("figcaption", caption)
    }
  })
} else {
  block(width: 100%, above: 1.1em, below: 1.1em, breakable: false)[
    #figure(
      image(path, width: width),
      caption: if caption != none {
        align(left, text(size: 0.86em, fill: main-color.transparentize(15%), caption))
      } else {
        none
      },
      supplement: none,
      numbering: none,
    )
  ]
}

#let _starlight-extra-assets = (
  ```js
  (function () {
    try {
      var k = 'starlight-theme';
      if (!localStorage.getItem(k)) {
        localStorage.setItem(k, 'dark');
      }
    } catch (e) {}
  })();
  ```,
  ```css
  @import url('https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:ital,wght@0,400;0,500;0,600;1,400&family=IBM+Plex+Sans:ital,wght@0,400;0,500;0,600;0,700;1,400&display=swap');
  :root {
    --sl-font: 'IBM Plex Sans', system-ui, -apple-system, sans-serif;
    --sl-font-mono: 'IBM Plex Mono', ui-monospace, SFMono-Regular, monospace;
    --ec-codeFontFml: 'IBM Plex Mono', ui-monospace, SFMono-Regular, monospace;
  }
  .apx {
    border-radius: 6px;
    border: 1px solid var(--sl-color-hairline-light, rgba(127, 127, 127, 0.25));
    border-left-width: 4px;
    padding: 0.75rem 1rem;
    margin: 1.1rem 0;
  }
  .apx > p:first-child { margin-top: 0.2rem; }
  .apx > p:last-child { margin-bottom: 0.2rem; }
  .apx .apx-title, .apx-table > .apx-title {
    display: block;
    font-weight: 650;
    font-variant: small-caps;
    letter-spacing: 0.03em;
    margin-bottom: 0.35rem;
  }
  .apx-note    { border-left-color: #60a5fa; background: rgba(29, 78, 216, 0.12); }
  .apx-example { border-left-color: #4ade80; background: rgba(21, 128, 61, 0.12); }
  .apx-paper   { border-left-color: #a78bfa; background: rgba(124, 58, 237, 0.12); }
  .apx-warning { border-left-color: #f87171; background: rgba(185, 28, 28, 0.12); }
  .apx-derive  { border-left-color: #38bdf8; background: rgba(47, 111, 143, 0.14); }
  .apx-check   { border-left-color: #fbbf24; background: rgba(180, 83, 9, 0.12); }
  .apx-table {
    margin: 1.1rem 0;
    overflow-x: auto;
  }
  .apx-table .apx-title {
    color: #86b88e;
  }
  .sl-markdown-content table {
    display: table;
    width: 100%;
    border-collapse: separate;
    border-spacing: 0;
    border-radius: 8px;
    overflow: hidden;
    border: 1px solid #355e3b;
    background: #191c22;
    margin: 0.75rem 0 1.1rem 0;
  }
  .sl-markdown-content table thead th {
    background: #244028;
    color: #e2f0e4;
    font-weight: 600;
    text-align: left;
    padding: 0.65rem 0.9rem;
    border-bottom: 2px solid #355e3b;
  }
  .sl-markdown-content table tbody td {
    padding: 0.58rem 0.9rem;
    border-bottom: 1px solid rgba(148, 163, 184, 0.16);
    vertical-align: top;
  }
  .sl-markdown-content table tbody tr:last-child td {
    border-bottom: none;
  }
  .sl-markdown-content table tbody tr:nth-child(even) {
    background: rgba(53, 94, 59, 0.18);
  }
  .sl-markdown-content table tbody tr:hover {
    background: rgba(53, 94, 59, 0.28);
  }
  :root[data-theme="light"] .apx-table .apx-title {
    color: #355e3b;
  }
  :root[data-theme="light"] .sl-markdown-content table {
    border-color: #b7c9ba;
    background: #f4f5f7;
  }
  :root[data-theme="light"] .sl-markdown-content table thead th {
    background: #355e3b;
    color: #f8faf8;
    border-bottom-color: #244028;
  }
  :root[data-theme="light"] .sl-markdown-content table tbody td {
    border-bottom-color: #dce2de;
  }
  :root[data-theme="light"] .sl-markdown-content table tbody tr:nth-child(even) {
    background: rgba(53, 94, 59, 0.10);
  }
  :root[data-theme="light"] .sl-markdown-content table tbody tr:hover {
    background: rgba(53, 94, 59, 0.16);
  }
  .inline-equation {
    font-size: 1.2em;
  }
  .block-equation {
    font-size: 1.35em;
    margin: 1rem 0;
    padding: 0.9rem 1.25rem;
    border-radius: 8px;
    border: 1px solid var(--sl-color-hairline-light, rgba(127, 127, 127, 0.28));
    background: var(--sl-color-gray-6, rgba(127, 127, 127, 0.08));
    overflow-x: auto;
  }
  .expressive-code pre,
  .expressive-code pre code {
    font-family: 'IBM Plex Mono', ui-monospace, SFMono-Regular, monospace !important;
    font-size: 1.02rem !important;
    line-height: 1.55 !important;
  }
  .expressive-code pre {
    background: #191c22 !important;
  }
  code.expressive-code-inline {
    font-family: 'IBM Plex Mono', ui-monospace, SFMono-Regular, monospace !important;
    font-size: 0.95em !important;
    padding: 0.12em 0.36em !important;
    border-radius: 4px !important;
    background: #191c22 !important;
  }
  :root[data-theme="light"] .expressive-code pre {
    background: #f4f5f7 !important;
  }
  :root[data-theme="light"] code.expressive-code-inline {
    background: #f4f5f7 !important;
  }
  ```,
)

#let project(title: "Apex Sensor Models Cookbook", description: auto, authors: (), kind: "page", plain-body) = {
  set document(
    author: authors,
    title: title,
  ) if not is-pdf-target

  if is-html-target {
    import "@preview/shiroa-starlight:0.4.0": starlight
    show: starlight.with(
      include "/book.typ",
      title: title,
      description: description,
      plain-body: plain-body,
      extra-assets: _starlight-extra-assets,
    )

    show heading.where(level: 1): it => if plain-text(it.body).trim() == title.trim() { none } else { it }

    show: markup-rules.with(
      web-theme: "starlight",
      themes: themes,
      list-indent: list-indent,
    )
    show math.equation: set text(font: "STIX Two Math", weight: 400)
    show: equation-rules.with(
      web-theme: "starlight",
      theme-box: theme-box,
    )
    show: code-block-rules.with(
      web-theme: "starlight",
      code-font: ("IBM Plex Mono", "DejaVu Sans Mono"),
      themes: themes,
    )

    plain-body
  } else {
    set page(
      paper: "a4",
      margin: (x: 18mm, y: 20mm),
      numbering: "1",
      header: context {
        if counter(page).get().first() > 1 [
          #set text(size: 8.5pt, fill: luma(120))
          Apex Sensor Models Cookbook
          #h(1fr)
          #counter(page).display("1")
        ]
      },
    ) if is-pdf-target

    set text(
      font: ("IBM Plex Sans", "Libertinus Serif"),
      fill: main-color,
      lang: "en",
    )

    set enum(indent: list-indent * 0.618, body-indent: list-indent)
    set list(indent: list-indent * 0.618, body-indent: list-indent)
    set par(leading: 0.68em, justify: false)
    set block(spacing: 0.85em)

    show heading: it => block(
      above: if it.level == 1 { 0.4em } else { 1.25em },
      below: 0.65em,
      sticky: true,
      it,
    )

    show link: set text(fill: dash-color)
    show raw: set text(font: ("IBM Plex Mono", "DejaVu Sans Mono"))
    show math.equation: set text(font: "STIX Two Math", weight: 400)
    show math.equation.where(block: true): it => block(
      width: 100%,
      breakable: false,
      inset: (x: 10pt, y: 8pt),
      radius: 4pt,
      stroke: 0.6pt + _border-muted,
      fill: rgb("#f8fafc"),
      align(center, it),
    )

    set table(
      stroke: (x, y) => (
        top: if y == 0 { 1pt + rgb("#355e3b") } else if y == 1 { 0.9pt + rgb("#355e3b") } else { 0.4pt + rgb("#cbd5e1") },
        bottom: 0.6pt + rgb("#94a3b8"),
        left: none,
        right: none,
      ),
      fill: (x, y) => if y == 0 {
        rgb("#355e3b")
      } else if calc.rem(y, 2) == 0 {
        rgb("#eef3ef")
      } else {
        none
      },
      inset: (x: 7pt, y: 5.5pt),
    )
    show table.cell.where(y: 0): set text(fill: white, weight: "semibold")

    show raw.where(block: false): it => box(
      fill: _code-bg,
      inset: (x: 3pt, y: 0pt),
      outset: (y: 2pt),
      radius: 2.5pt,
      text(fill: _code-fg, it),
    )
    show raw.where(block: true): it => block(
      width: 100%,
      breakable: true,
      inset: (x: 9pt, y: 7pt),
      radius: 4pt,
      stroke: 0.6pt + _border-muted,
      fill: _code-bg,
      {
        set text(fill: _code-fg)
        set par(justify: false)
        it
      },
    )

    plain-body
  }
}

#let part-style = it => {
  if is-pdf-target {
    pagebreak(weak: true)
    align(center + horizon)[
      #text(size: 20pt, weight: "bold", it)
    ]
    pagebreak(weak: true)
  } else {
    heading(level: 1, it)
  }
}
