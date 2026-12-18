# Guide sources

The website is built from the files in this folder by `site/build_site.py`. Edit these, run the builder, commit
`site/dist/`.

| File | Page |
|---|---|
| `index.md` | The front page (`index.html`). Also lists the reference pages for the whole site |
| `build.md` | Part 1: build the robot |
| `pid.md` | Part 2: balance it with a PID |
| `rl.md` | Part 3: reinforcement learning |
| `public/index.md` | The public front page (`index.html`): what the robot is and does, and the email signup |
| `public/guide.md` | The signup page (`guide/index.html`), where every video and post links |

The guides and reference pages are built into `site/dist/kit/`, the build kit the signup email links to, with
`teeter-build-kit.zip` (the guide as a PDF, parts list, step checklist, print files, wiring sheet). The kit is unlisted
and noindex; the old page addresses (`build.html` and so on) lead to the signup. After a guide changes, run
`site/make_pdf.py` (needs Chrome) and build again, so the zip carries the new PDF.

## Format

Each file is front matter, then markdown.

```
---
slug: build                      page name: build.html
order: 1                         position in the numbered path on the front page (leave out for the front page)
nav: Build                       short name for the menu
title: Build the robot           page heading
lede: One sentence under the heading.
reference: body | The body | docs/snap.md + out/snap/design.md | viewer=out/snap/print/*.stl | fold=Build log | lede=...
fact: mass = out/snap/design.md: \*\*Total\*\* \| \| \*\*(\d+)\*\*
fact: cost = README.md: \*\*about (\$\d+)\*\* || other/file.md: ...
---
```

- **reference**: a reference page built from repo files. `file#Heading;Other heading` takes the file's
  introduction and only those `##` sections; `+` joins files; `fold=` puts the named sections at the end, folded; `viewer=` adds the 3D viewer and
  download buttons for the STL files. Any guide can link to a reference page as `slug.html`.
- **fact**: a number or phrase read from a repo file at build time: a regex (the first group is kept), or `$a.b`
  for a path into a JSON file. `||` gives fallbacks. Use it in the text as `{{name}}`. A fact that cannot be found
  stops the build, so a changed file never leaves a wrong number on the site.

The body:

- Text before the first heading is the page's introduction.
- `# Heading` starts a group of steps (optional).
- `## Heading` is one step. Steps are numbered on the page. Every step has exactly one thing to do and **one**
  `**Check:**` line saying how you know it worked; it may have one `**If it does not work:**` line pointing at a
  reference page. The builder stops if a step has no check or two.
- `![caption](path)` on its own line is the step's picture. `path | other` gives a fallback; `path@x0,y0,x1,y1`
  crops a region (pixels) out of a larger picture.
- Directives, each on its own line:
  - `[[hero video.mp4 | poster.jpg | model.glb | caption]]` the front page's opening: the robot in motion beside a 3D
    view the reader can turn. Use a clip of the real robot when there is one, an animation until then
  - `[[facts Label=value | Label=value]]` a row of key facts
  - `[[status README.md | Title]]` the `**Status:**` paragraph of that file, in a box
  - `[[warning Title | text]]` a box for something the reader must not miss
  - `[[path]]` the guides as numbered cards (front page)
  - `[[table file | Heading]]` the first table under that heading in a file
  - `[[para file | words | Label]]` the paragraph of a file that contains the words; with a label, in a box
  - `[[stl glob]]` download buttons for print files; `[[viewer glob]]` the 3D viewer
  - `[[svg path | caption]]` a drawing at full size
  - `[[file path | label]]` a link to a file in the repository on GitHub
  - `[[download path | label]]` a copy of a file served by the site, with a download button
  - `[[signup Headline | paragraph]]` the email signup (the brz-mail form `FORM_KEY` in `site/build_site.py`). Its embed
    reads `utm_*` from the page's own address, so never redirect a page that carries it
  - `[[pack label]]` a download button for the kit zip (kit pages only)

Paths are from the top of the repository. The robot's name, repository and site address are constants at the top
of `site/build_site.py`, so the same files and builder can make a guide site for another robot.
