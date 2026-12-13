// Combined PDF ebook template for Shiroa books.
#import "@preview/shiroa:0.4.0": *
#import "page.typ": project, part-style, main-color

#let _page-project = project

#let project(title: "", subtitle: "", authors: (), spec: "", inc: none, content) = {
  set document(
    author: authors,
    title: title,
  )

  show: _page-project.with(title: title, authors: authors)

  if title != "" {
    align(center + horizon)[
      #text(size: 26pt, weight: "bold", fill: main-color, title)
      #if subtitle != "" [
        #v(0.6em)
        #text(size: 12pt, fill: luma(110), subtitle)
      ]
      #if authors.len() > 0 [
        #v(1.2em)
        #text(size: 11pt, authors.join(", "))
      ]
    ]
    pagebreak()
    outline(title: "Contents", depth: 2, indent: auto)
    pagebreak()
  }

  external-book(spec: inc(spec))

  context {
    let mt = book-meta-state.final()
    let styles = (inc: inc, part: part-style, chapter: it => { pagebreak(weak: true); it })

    if mt != none {
      mt.summary.map(it => visit-summary(it, styles)).sum()
    }
  }

  content
}
