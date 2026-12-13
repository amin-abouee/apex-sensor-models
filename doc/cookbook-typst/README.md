# Apex Sensor Models Cookbook (Typst + Shiroa)

Typst + Shiroa edition of *Apex Sensor Models Cookbook* using Shiroa's default dark Starlight template.

## Build and Preview

```bash
# Live local server (dark Starlight default)
shiroa serve --mode=static-html doc/cookbook-typst --addr 127.0.0.1:25520

# Static HTML site build -> doc/cookbook-typst/book/
shiroa build --mode=static-html doc/cookbook-typst

# Combined PDF ebook -> doc/cookbook-typst/book/apex-sensor-models-cookbook.pdf
typst compile --root doc/cookbook-typst doc/cookbook-typst/pdf.typ doc/cookbook-typst/book/apex-sensor-models-cookbook.pdf
```

## House Macros

Chapters import `/book.typ`:

- `#apx-note`, `#apx-example`, `#apx-paper`, `#apx-warning`, `#apx-derive`, `#apx-check`
- `#apx-table`, `#apx-symbols`
- `#apx-figure("/assets/figures/<name>.svg", caption: [...])`
- `#cross-link("/src/...")[...]`
