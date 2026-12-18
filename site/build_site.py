"""Build the robot's website into site/dist/: plain static files, every link and asset relative, no server code.

    python site/build_site.py
    cd site/dist && python -m http.server 8000      # preview: the 3D viewer needs http, not file://

Two parts (lead magnet, 2026-12-18). The public pages (site/dist/index.html, site/dist/guide/) say what the robot is and
does and carry one email signup (a brz-mail form). The build kit (site/dist/kit/: the step-by-step guides, the
reference pages and teeter-build-kit.zip) is what the signup email links to. It is unlisted and noindex, not secret:
the repository stays public. The old page addresses (build.html and so on) send visitors to the signup.
guide/public/*.md are the public pages; guide/*.md are the kit. After a guide changes, run site/make_pdf.py and build
again, so the zip carries the new PDF.

Everything comes from the repository. guide/*.md are the pages (the front page and one step-by-step guide per part);
their front matter lists the reference pages, which are rendered from the repo's own docs. Every number, table,
picture and drawing is pulled from the repo files at build time. The source format is described in guide/README.md:
front matter (slug, order, nav, title, lede, reference:, fact:), then markdown where '## ' is one step with one
'**Check:**'. The build stops on any problem (a missing fact, a step without exactly one check, a broken link), so a
changed file never leaves a wrong page behind.

To make a site for another robot: change the constants below, write its guide/*.md, run this.
Commit site/dist/; .github/workflows/pages.yml publishes it.
"""
import json, re, shutil, html, pathlib, sys
import markdown
from PIL import Image

# ------------------------------------------------------------------------------------------- the robot
ROBOT = 'Teeter'
REPO_URL = 'https://github.com/buildrobotz/teeter-robot'
SITE_URL = 'https://teeter.buildrobotz.com'
ORG, ORG_URL = 'BuildRobotz', 'https://buildrobotz.com'
LICENCE = 'code MIT, docs and CAD CC BY-SA 4.0'

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC, PUBLIC, GUIDE = ROOT / 'site' / 'src', ROOT / 'site' / 'dist', ROOT / 'guide'
KIT = 'kit'                     # the build kit's folder on the site; the signup email links to SITE_URL/kit/
DIST = PUBLIC / KIT             # where copy_file and copy_img write: the kit while it is built, then the public pages
PACK = f'{ROBOT.lower()}-build-kit.zip'
GUIDE_PDF = ROOT / 'site' / 'pack' / f'{ROBOT.lower()}-build-guide.pdf'   # made by site/make_pdf.py
# The email signup: a brz-mail form (form key, address). Its embed reads utm_* from the page's own address.
FORM_KEY, MAIL_URL = 'teeter-guide', 'https://mail.buildrobotz.com'
MD = dict(extensions=['tables', 'fenced_code', 'sane_lists', 'toc'])
BUILTIN = dict(robot=ROBOT, repo_url=REPO_URL, site_url=SITE_URL)
COLORS = ('#e8862a', '#f2b84b', '#2a9ea8', '#cfcfc8')
VIEWER_JS = '''<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/build/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/loaders/STLLoader.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/loaders/GLTFLoader.js"></script>
<script src="assets/viewer.js"></script>'''

PROBLEMS = []
IMG_SIZE = {}       # url -> (w, h) of every picture copied, so pages reserve its space and #links land where they should


def problem(msg):
    PROBLEMS.append(msg)
    print('  PROBLEM:', msg)


# ------------------------------------------------------------------------------------------- markdown and html helpers
def label_table(t):
    heads = [re.sub(r'<[^>]+>', '', h).strip() for h in re.findall(r'<th[^>]*>(.*?)</th>', t, re.S)]
    if len(heads) < 3:
        return t
    def row(m):
        cells = iter(heads)
        return re.sub(r'<td(?=[\s>])', lambda c: f'<td data-label="{html.escape(next(cells, ""), quote=True)}"', m.group(0))
    t = re.sub(r'<tr>.*?</tr>', row, t, flags=re.S)
    return t.replace('<table', '<table class="stack"', 1)

def md(text):
    out = markdown.markdown(text, **MD)
    out = re.sub(r'<table>.*?</table>', lambda m: label_table(m.group(0)), out, flags=re.S)
    return re.sub(r'<table', '<div class="tablewrap"><table', out).replace('</table>', '</table></div>')

def strip_p(h):
    return re.sub(r'^<p>|</p>$', '', h.strip())

def slugify(t):
    return re.sub(r'[^a-z0-9]+', '-', re.sub(r'<[^>]+>', '', t).lower()).strip('-')

def contents(body, rail=None):
    """'On this page': a sticky column beside the text on wide screens, a fold above it on narrow ones."""
    if rail is None:
        rail = [('h2', i, re.sub(r'<[^>]+>', '', t)) for i, t in re.findall(r'<h2 id="([^"]+)">(.*?)</h2>', body, re.S)]
    if len(rail) < 2:
        return '', ''
    items = ''.join(f'<li class="{lv}"><a href="#{i}">{html.escape(html.unescape(t))}</a></li>' for lv, i, t in rail)
    deep = ' deep' if any(lv == 'h3' for lv, _, _ in rail) else ''
    return (f'<nav class="onpage{deep}" aria-label="On this page"><div class="label">On this page</div><ol>{items}</ol></nav>',
            f'<details class="toc"><summary>On this page</summary><ol>{items}</ol></details>')

def sized(body):
    def add(m):
        tag, src = m.group(0), m.group(1)
        if ' width=' in tag or src not in IMG_SIZE:
            return tag
        w, h = IMG_SIZE[src]
        return tag[:-1] + f' width="{w}" height="{h}">'
    return re.sub(r'<img [^>]*?src="([^"]+)"[^>]*>', add, body)

def fold_sections(body, names):
    """h2 sections whose title starts with one of names move to the end, each folded into a <details>."""
    parts = re.split(r'(<h2 id="[^"]+">.*?</h2>)', body, flags=re.S)
    keep, fold = parts[0], ''
    for i in range(1, len(parts), 2):
        title = html.unescape(re.sub(r'<[^>]+>', '', parts[i])).strip()
        if any(title.lower().startswith(n.strip().lower()) for n in names if n.strip()):
            hid = re.search(r'id="([^"]+)"', parts[i]).group(1)
            fold += f'<details class="ref" id="{hid}"><summary>{html.escape(title)}</summary>{parts[i + 1]}</details>'
        else:
            keep += parts[i] + parts[i + 1]
    return keep + (f'<h2 id="more-detail">More detail</h2>{fold}' if fold else '')


# ------------------------------------------------------------------------------------------- files into dist/
def copy_file(src, dst):
    src = pathlib.Path(src)
    if not src.exists():
        return None
    (DIST / dst).parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(src, DIST / dst)
    return dst

def asset_name(p, crop=None):
    rel = p.resolve().relative_to(ROOT).with_suffix('').as_posix()
    return re.sub(r'[^A-Za-z0-9]+', '_', rel) + ('_' + '_'.join(map(str, crop)) if crop else '')

def copy_img(p, crop=None, w=1100):
    """A picture as a JPEG in assets/, optionally cropped to (x0, y0, x1, y1)."""
    p = pathlib.Path(p)
    name = f'assets/{asset_name(p, crop)}.jpg'
    if name not in IMG_SIZE or not (DIST / name).exists():   # the kit and the public pages each get a copy
        im = Image.open(p).convert('RGB')
        if crop:
            im = im.crop(crop)
        if im.width > w:
            im = im.resize((w, int(im.height * w / im.width)))
        im.save(DIST / name, 'JPEG', quality=82)
        IMG_SIZE[name] = im.size
    return name

def btns(items):
    return ' '.join(f'<a class="btn" href="{u}"{" download" if d else ""}>{html.escape(l)}</a>' for l, u, d in items if u)

def fig(url, cap, cls='fig'):
    return f'<figure class="{cls}"><img src="{url}" alt="{html.escape(cap)}" loading="lazy"><figcaption>{html.escape(cap)}</figcaption></figure>'


# ------------------------------------------------------------------------------------------- one source file
class Page:
    """One guide/*.md: its front matter, facts and body."""
    def __init__(self, path):
        self.path = path
        text = path.read_text()
        m = re.match(r'---\n(.*?)\n---\n', text, re.S)
        if not m:
            raise SystemExit(f'{path}: no front matter')
        self.meta, self.refs, self.facts = {}, [], dict(BUILTIN)
        for line in m.group(1).splitlines():
            if not line.strip() or line.lstrip().startswith('#'):
                continue
            k, _, v = line.partition(':'); k, v = k.strip(), v.strip()
            if k == 'reference':
                p = [x.strip() for x in v.split(' | ')]
                self.refs.append(dict(slug=p[0], label=p[1], src=p[2], opts=dict(x.split('=', 1) for x in p[3:])))
            elif k == 'fact':
                name, _, spec = v.partition(' = ')
                self.facts[name.strip()] = self.fact(spec.strip(), name.strip())
            else:
                self.meta[k] = v
        self.body = text[m.end():]
        self.slug = self.meta['slug']
        self.nav = self.meta.get('nav', self.slug)
        self.title = self.meta.get('title', self.nav)
        self.lede = self.meta.get('lede', '')
        self.order = int(self.meta['order']) if 'order' in self.meta else None
        self.steps = len(re.findall(r'^## ', self.body, re.M)) if self.order else 0

    def fact(self, spec, name):
        for alt in spec.split(' || '):
            f, _, rx = alt.partition(': ')
            p = ROOT / f.strip()
            if not p.exists():
                continue
            if rx.startswith('$'):
                v = json.loads(p.read_text())
                try:
                    for k in rx[1:].split('.'):
                        v = v[int(k)] if isinstance(v, list) else v[k]
                    return str(v)
                except (KeyError, IndexError, ValueError, TypeError):
                    continue
            m = re.search(rx, p.read_text(), re.S)
            if m:
                return next((g for g in m.groups() if g is not None), m.group(0)) if m.groups() else m.group(0)
        problem(f'{self.path.name}: fact "{name}" not found ({spec})')
        return None

    def fill(self, text):
        def one(m):
            v = self.facts.get(m.group(1))
            if v is None:
                problem(f'{self.path.name}: {{{{{m.group(1)}}}}} has no value')
                return '??'
            return v
        return re.sub(r'\{\{(\w+)\}\}', one, text)


# ------------------------------------------------------------------------------------------- links, pictures, pieces of repo files
SITE = {}           # repo file -> page on the site; filled once all sources are read

def url_for(p):
    """Where the site points for a repo file: its page if it has one, a copy for pictures and PDFs, else GitHub."""
    p = p.resolve()
    try:
        rel = p.relative_to(ROOT).as_posix()
    except ValueError:
        return None
    if rel in SITE:
        return SITE[rel]
    if p.suffix == '.png' and p.exists():
        return copy_img(p)
    if p.suffix in ('.pdf', '.svg') and p.exists():
        return copy_file(p, f'assets/{asset_name(p)}{p.suffix}')
    if p.exists():
        return f'{REPO_URL}/{"tree" if p.is_dir() else "blob"}/main/{rel}'
    return None

def find(path, base):
    """A path as the docs write them: next to the doc, else from the top of the repository."""
    return next((c for c in (ROOT / base / path, ROOT / path) if c.exists()), None)

def svg_fig(p, cap):
    s = p.read_text()
    m = re.search(r"<svg[^>]*?width=['\"]([\d.]+)(?:pt|px)?['\"][^>]*?height=['\"]([\d.]+)(?:pt|px)?['\"]", s)
    size = f' width="{round(float(m.group(1)))}" height="{round(float(m.group(2)))}"' if m else ''
    url = copy_file(p, f'assets/{asset_name(p)}.svg')
    return (f'<figure class="fig wide"><div class="svgwrap"><a href="{url}"><img src="{url}" alt="{html.escape(cap)}"{size}></a></div>'
            f'<figcaption><b>{html.escape(cap.upper())}</b> · open the drawing for full size, or '
            f'<a href="{url}" download="{ROBOT.lower()}_{p.name}">download {p.name}</a></figcaption></figure>')

def token(tokens, htm):
    tokens.append(htm)
    return f'\n\nXTOKEN{len(tokens) - 1}X\n\n'

def untoken(out, tokens):
    for i in range(len(tokens) - 1, -1, -1):
        out = out.replace(f'<p>XTOKEN{i}X</p>', tokens[i]).replace(f'XTOKEN{i}X', tokens[i])
    return out

def repo_md(text, base, tokens, seen=None):
    """Repo markdown ready for md(): pictures copied (SVG drawings full size), links and `paths` pointed at the site."""
    def image(m):
        alt, path = m.group(1), m.group(2)
        p = (ROOT / base / path).resolve()
        if seen is not None:
            if p in seen:
                return ''
            seen.add(p)
        if not p.exists():
            problem(f'picture {path} (from {base or "."}) missing'); return ''
        if p.suffix == '.svg':
            return token(tokens, svg_fig(p, alt or p.stem))
        return f'![{alt}]({url_for(p)})'
    text = re.sub(r'!\[([^\]]*)\]\(([^)\s]+)\)', image, text)
    def link(m):
        label, path = m.group(1), m.group(2)
        if re.match(r'[a-z]+:|#|XTOKEN', path) or path.endswith('.html') or '.html#' in path:
            return m.group(0)
        f, _, frag = path.partition('#')
        u = url_for(ROOT / base / f)
        if not u:
            problem(f'link to {path} (from {base or "."}): no such file')
            return m.group(0)
        return f'[{label}]({u}{"#" + frag if frag else ""})'
    text = re.sub(r'(?<![!\]])\[([^\]]+)\]\(([^)\s]+)\)', link, text)
    def code(m):
        path = m.group(1)
        if not re.search(r'[./]', path) or not re.search(r'/|\.(py|md|ino|h|json|stl|pdf|svg|png|txt|example|zip|csv)$', path):
            return m.group(0)
        found = find(path, base)
        u = url_for(found) if found else None
        return f'[`{path}`]({u})' if u else m.group(0)
    return re.sub(r'(?<![`\[])`([\w.][\w./-]*)`(?![`\]])', code, text)

def read(rel):
    p = ROOT / rel
    if not p.exists():
        problem(f'{rel} missing')
        return ''
    return p.read_text()

def block(rel, needle):
    """The paragraph or list item in a repo file that contains needle."""
    for b in re.split(r'\n\s*\n|\n(?=\s*(?:\d+\.|[-*]) )', read(rel)):
        if needle in b:
            return re.sub(r'^\s*(?:\d+\.|[-*])\s+', '', b.strip())
    return None

def table(rel, heading):
    """The first markdown table under the heading (any level) that starts with heading."""
    m = re.search(r'^#{1,5} ' + re.escape(heading) + r'.*?\n(.*?)(?=^#{1,5} |\Z)', read(rel), re.S | re.M)
    tab = m and re.search(r'((?:^\|.*\|[ \t]*\n?)+)', m.group(1), re.M)
    return tab.group(1) if tab else None

def files(globs):
    out = []
    for g in globs.split():
        hits = sorted(ROOT.glob(g))
        if not hits:
            problem(f'nothing matches {g}')
        out += [h for h in hits if h not in out]
    return out

def picture(spec):
    """'path | fallback', each optionally 'path@x0,y0,x1,y1': the first that exists, as (path, crop)."""
    for alt in spec.split(' | '):
        path, _, crop = alt.strip().partition('@')
        hits = sorted(ROOT.glob(path))
        if hits:
            return hits[0], (tuple(int(v) for v in crop.split(',')) if crop else None)
    problem(f'no picture for {spec!r}')
    return None, None


# ------------------------------------------------------------------------------------------- directives
def directive(pg, kind, args, tokens):
    a = [x.strip() for x in args.split(' | ')] if args else []
    if kind == 'facts':
        cells = [x.partition('=') for x in a]
        return '<dl class="facts">' + ''.join(f'<div><dt>{html.escape(k.strip())}</dt><dd>{html.escape(v.strip())}</dd></div>' for k, _, v in cells) + '</dl>'
    if kind == 'status':
        b = block(a[0], '**Status:**')
        if not b:
            problem(f'no **Status:** paragraph in {a[0]}'); return ''
        b = re.sub(r'\s+', ' ', b.replace('**Status:**', '')).strip()
        b = b[:1].upper() + b[1:]
        return f'<div class="note refnote"><b>{html.escape(a[1] if len(a) > 1 else "Status")}</b>{strip_p(md(repo_md(b, "", tokens)))}</div>'
    if kind == 'warning':
        return f'<div class="note warn"><b>{html.escape(a[0])}</b>{html.escape(" | ".join(a[1:]))}</div>'
    if kind == 'path':
        items = ''.join(f'<li><a href="{g.slug}.html"><span class="n">{g.order}</span><b>{html.escape((lambda s: s[:1].upper() + s[1:])(g.title.split(": ", 1)[-1]))}</b>'
                        f'<span>{html.escape(g.lede)}</span><small>{g.steps} steps</small></a></li>' for g in GUIDES)
        return f'<ol class="path">{items}</ol>'
    if kind == 'table':
        t = table(a[0], a[1])
        if not t:
            problem(f'no table under "{a[1]}" in {a[0]}'); return ''
        return md(repo_md(t, str(pathlib.Path(a[0]).parent).replace('.', ''), tokens))
    if kind == 'para':
        b = block(a[0], a[1])
        if not b:
            problem(f'no paragraph with "{a[1]}" in {a[0]}'); return ''
        htm = md(repo_md(b, str(pathlib.Path(a[0]).parent).replace('.', ''), tokens))
        return f'<div class="check"><b>{html.escape(a[2])}</b>{htm}</div>' if len(a) > 2 else htm
    if kind == 'stl':
        items = [(f.name, copy_file(f, f'models/{f.name}'), True) for f in files(a[0])]
        return f'<p class="files">{btns(items)}</p>' if items else ''
    if kind == 'hero':
        # [[hero video.mp4 | poster.jpg | model.glb | video caption]]: the front page's opening. The robot in motion
        # (a clip of the real robot when there is one, an animation until then) beside a 3D view the reader can turn.
        vid, poster, model = (ROOT / a[0], ROOT / a[1], ROOT / a[2])
        for f in (vid, poster, model):
            if not f.exists():
                problem(f'hero: {f.relative_to(ROOT)} missing'); return ''
        v = copy_file(vid, f'assets/video/{vid.name}'); pj = copy_file(poster, f'assets/video/{poster.name}')
        models = [dict(label=ROBOT, file=copy_file(model, f'models/{model.name}'))]
        cap = html.escape(a[3]) if len(a) > 3 else ''
        return ('<section class="wide hero2"><figure class="hero"><video src="' + v + '" poster="' + pj + '" autoplay muted loop playsinline controls preload="metadata"></video>'
                f'<figcaption>{cap}</figcaption></figure>'
                '<figure class="hero"><div class="viewer" data-models=\'' + json.dumps(models) + '\'><canvas class="view"></canvas>'
                '<span class="hint">drag to turn · scroll to zoom</span></div><div class="bar vbar" hidden></div>'
                f'<figcaption>The design in 3D. Drag to turn it.</figcaption></figure></section>')
    if kind == 'viewer':
        fs = [f for f in files(a[0]) if f.suffix in ('.stl', '.glb')]
        models = [dict(label=f.stem.replace('_', ' '), file=copy_file(f, f'models/{f.name}'), color=COLORS[i % len(COLORS)]) for i, f in enumerate(fs)]
        return ('<section class="wide"><div class="viewer" data-models=\'' + json.dumps(models) + '\'><canvas class="view"></canvas>'
                '<span class="hint">drag to orbit · scroll to zoom</span></div>'
                '<div class="bar vbar" style="border:1px solid var(--rule);border-top:0;border-radius:0 0 6px 6px"></div></section>') if models else ''
    if kind == 'svg':
        p = ROOT / a[0]
        if not p.exists():
            problem(f'drawing {a[0]} missing'); return ''
        return svg_fig(p, a[1] if len(a) > 1 else p.stem)
    if kind == 'file':
        p = ROOT / a[0]
        if not p.exists():
            problem(f'file {a[0]} missing'); return ''
        rel = p.resolve().relative_to(ROOT).as_posix()
        return f'<p class="files">{btns([(a[1] if len(a) > 1 else p.name, f"{REPO_URL}/blob/main/{rel}", False), ("Raw file", f"{REPO_URL}/raw/main/{rel}", False)])}</p>'
    if kind == 'signup':
        # [[signup Headline | one paragraph]]: the brz-mail form. Signing up sends one email with the link to the kit.
        form = f'{MAIL_URL}/p/{FORM_KEY}'
        return (f'<section class="signup" id="get-the-guide"><h2>{html.escape(a[0])}</h2>'
                + (f'<p>{html.escape(a[1])}</p>' if len(a) > 1 else '')
                + f'<div data-brz-form="{FORM_KEY}" data-brz-look="plain"></div>'
                f'<script src="{MAIL_URL}/f/{FORM_KEY}/embed.js" async></script>'
                f'<noscript><p>The sign-up form needs JavaScript. <a href="{form}">Sign up on this page instead.</a></p></noscript>'
                f'<p class="src">Free. One email with the download link. Form not showing? <a href="{form}">Sign up here.</a></p></section>')
    if kind == 'pack':
        # [[pack label]]: the whole kit as one zip (made by make_pack once the pages are built)
        return f'<p class="files">{btns([(a[0] if a else "Download the kit", PACK, True)])}</p>'
    if kind == 'download':
        p = ROOT / a[0]
        if not p.exists():
            problem(f'file {a[0]} missing'); return ''
        return f'<p class="files">{btns([(a[1] if len(a) > 1 else p.name, copy_file(p, f"assets/{asset_name(p)}{p.suffix}"), True)])}</p>'
    problem(f'{pg.path.name}: unknown directive [[{kind}]]')
    return ''

def render_md(pg, text, tokens, picture_first=False):
    """Directives and pictures to tokens, then markdown. With picture_first the first picture is returned separately."""
    lead = None
    def pic(m):
        nonlocal lead
        cap = m.group(1)
        p, crop = picture(m.group(2))
        if not p:
            return ''
        htm = svg_fig(p, cap) if p.suffix == '.svg' else fig(copy_img(p, crop), cap, 'fig' if pg.order else 'fig hero')
        if picture_first and lead is None:
            lead = htm; return ''
        return token(tokens, htm)
    text = re.sub(r'^!\[([^\]]*)\]\(([^)]+)\)[ \t]*$', pic, text, flags=re.M)
    text = re.sub(r'^\[\[(\w+)\s*(.*?)\]\][ \t]*$', lambda m: token(tokens, directive(pg, m.group(1), m.group(2).strip(), tokens)), text, flags=re.M)
    return untoken(md(repo_md(text, '', tokens)), tokens), lead


# ------------------------------------------------------------------------------------------- pages
def render_guide(pg):
    """A guide: introduction, then numbered steps, each with one check."""
    tokens = []
    parts = re.split(r'^(#{1,2}) (.+)\n', pg.fill(pg.body), flags=re.M)
    top, _ = render_md(pg, parts[0], tokens)
    out, rail, n = [f'<section class="prose guide-top">{top}</section>'], [], 0
    for i in range(1, len(parts), 3):
        level, title, text = parts[i], parts[i + 1].strip(), parts[i + 2]
        if level == '#':
            hid = slugify(title)
            htm, _ = render_md(pg, text, tokens)
            out.append(f'<section class="prose milestone"><h2 id="{hid}">{html.escape(title)}</h2>{htm}</section>')
            rail.append(('h2', hid, title)); continue
        n += 1; hid = f'step-{n}'
        checks = re.findall(r'^\*\*Check:\*\*', text, re.M)
        if len(checks) != 1:
            problem(f'{pg.path.name}: step {n} "{title}" has {len(checks)} **Check:** lines (needs exactly one)')
        chk = re.search(r'^\*\*Check:\*\*\s*(.+?)(?=\n\s*\n|\n\*\*If it does not work|\Z)', text, re.S | re.M)
        ifn = re.search(r'^\*\*If it does not work:\*\*\s*(.+?)(?=\n\s*\n|\Z)', text, re.S | re.M)
        for m in (chk, ifn):
            if m:
                text = text.replace(m.group(0), '')
        wide = []
        text = re.sub(r'^\[\[(?:svg|viewer)\b.*?\]\][ \t]*$', lambda m: wide.append(m.group(0)) or '', text, flags=re.M)
        htm, lead = render_md(pg, text, tokens, picture_first=True)
        wide_htm = ''.join(render_md(pg, w, tokens)[0] for w in wide)
        tail = ''
        if chk:
            c = chk.group(1).strip(); c = c[:1].upper() + c[1:]
            tail += f'<div class="check"><b>Check</b>{strip_p(render_md(pg, c, tokens)[0])}</div>'
        if ifn:
            tail += f'<p class="ifnot"><b>If it does not work:</b> {strip_p(render_md(pg, ifn.group(1), tokens)[0])}</p>'
        out.append(f'<section class="step" id="{hid}"><h3><span class="num">{n}</span>{html.escape(title)}</h3>'
                   f'<div class="step-main{" has-lead" if lead else ""}">{lead or ""}<div class="prose">{htm}</div></div>{wide_htm}{tail}</section>')
        rail.append(('h3', hid, f'{n}. {title}'))
    words = len(re.sub(r'<[^>]+>', ' ', ''.join(out)).split())
    print(f'  {pg.slug}: {n} steps, about {words} words (tables and captions included)')
    return '\n'.join(out), rail

def render_home(pg):
    tokens = []
    htm, _ = render_md(pg, pg.fill(pg.body), tokens)
    return f'<section class="prose">{htm}</section>', None

def render_ref(ref):
    tokens, seen, out = [], set(), ''
    opts = ref['opts']
    for spec in ref['src'].split(' + '):
        f, _, names = spec.strip().partition('#')
        text = read(f)
        base = str(pathlib.Path(f).parent).replace('.', '')
        text = re.sub(r'\A# [^\n]*\n', '', text)
        parts = re.split(r'^## (.+)\n', text, flags=re.M)
        pre, secs = parts[0], [(parts[i].strip(), parts[i + 1]) for i in range(1, len(parts), 2)]
        if names:
            want = names.split(';')
            secs = [(t, b) for t, b in secs if any(t.lower().startswith(w.lower()) for w in want)]
            if len(secs) < len(want):
                problem(f'{ref["slug"]}: not every one of {names!r} found in {f}')
        text = pre + ''.join(f'## {t}\n{b}' for t, b in secs)
        out += f'<section class="prose">{untoken(md(repo_md(text, base, tokens, seen)), tokens)}</section>'
    if opts.get('fold'):
        out = fold_sections(out, opts['fold'].split(';'))
    if opts.get('viewer'):
        out = directive(None, 'viewer', opts['viewer'], tokens) + directive(None, 'stl', opts['viewer'], tokens) + out
    return out, None


def page(slug, title, lede, label, body, rail):
    cur = ' aria-current="page"'
    nav = ''.join(f'<a href="{s}.html"{cur if s == slug else ""}>{html.escape(l)}</a>' for s, l in NAV)
    refnav = ' · '.join(f'<a href="{r["slug"]}.html"{cur if r["slug"] == slug else ""}>{html.escape(r["label"])}</a>' for r in REFS)
    order = [g.slug for g in [HOME] + GUIDES]
    prev = nxt = '<span></span>'
    if slug in order:
        i = order.index(slug); lab = dict(NAV)
        if i:
            prev = f'<a href="{order[i - 1]}.html">&larr; {html.escape(lab[order[i - 1]])}</a>'
        if i + 1 < len(order):
            nxt = f'<a href="{order[i + 1]}.html">{html.escape(lab[order[i + 1]])} &rarr;</a>'
    body = sized(body)
    side, fold = contents(body, rail)
    scripts = VIEWER_JS if 'class="viewer"' in body else ''
    ref = slug in {r['slug'] for r in REFS}
    sub = f'<nav class="subnav" aria-label="Reference pages"><span>Reference:</span>{refnav}</nav>' if ref else ''
    note = ('<div class="note refnote"><b>Reference</b>Detail behind the guides. You do not need this page to finish a step: '
            'each step links to the section it needs.</div>') if ref else ''
    return f'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>{html.escape(ROBOT if slug == "index" else label)} · {ROBOT} robot</title>
<meta name="description" content="{html.escape(lede)}"><meta name="robots" content="noindex">
<meta property="og:title" content="{html.escape(title)}"><meta property="og:description" content="{html.escape(lede)}">
<link rel="icon" href="data:,"><link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Bricolage+Grotesque:opsz,wght@12..96,500;12..96,800&family=IBM+Plex+Sans:wght@400;500;600&family=IBM+Plex+Mono:wght@400;500&display=swap">
<link rel="stylesheet" href="assets/style.css"></head>
<body>
<div class="crumb"><div class="wrap"><a href="{ORG_URL}/">{ORG}</a><span aria-hidden="true">/</span><a href="{ORG_URL}/robots/">Robots</a><span aria-hidden="true">/</span><span>{ROBOT}</span></div></div>
<header class="top"><div class="wrap"><a class="brand" href="index.html">{ROBOT}<span>.</span></a><nav aria-label="Pages">{nav}</nav></div></header>
<div class="wrap layout"><aside class="rail">{side}</aside><main{' class="refpage"' if ref else ''}>
<header><div class="eyebrow">{ORG} robot · {html.escape(label)}</div><h1>{html.escape(title)}</h1><p class="lede">{html.escape(lede)}</p></header>
{sub}{note}{fold}{body}
<div class="pager">{prev}{nxt}</div>
</main></div>
<footer><div class="wrap layout"><div></div><div>{ROBOT} is an open robot from <a href="{ORG_URL}/">{ORG}</a>. Simulation figures are labelled as such. Building it involves lithium-ion cells, soldering and moving parts: check each step with a meter and build at your own risk. Code, print files and firmware: <a href="{REPO_URL}">{REPO_URL.split("//")[1]}</a> ({LICENCE}).<br>
<a href="{ORG_URL}/robots/">More robots to build</a> · <a href="{ORG_URL}/">Learn robotics with {ORG}</a></div></div></footer>
<script>(function(){{var a=document.querySelector('nav [aria-current]');if(a&&a.parentNode.scrollWidth>a.parentNode.clientWidth)a.parentNode.scrollLeft=a.offsetLeft-a.parentNode.clientWidth/2+a.offsetWidth/2;
function op(){{var t=location.hash&&document.getElementById(decodeURIComponent(location.hash.slice(1)));for(var e=t;e;e=e.parentElement)if(e.tagName==='DETAILS')e.open=true;if(t)t.scrollIntoView();}}
addEventListener('hashchange',op);op();
var ls=[].slice.call(document.querySelectorAll('.onpage a'));if(ls.length&&'IntersectionObserver'in window){{var hs=ls.map(function(l){{return document.getElementById(decodeURIComponent(l.hash.slice(1)))}});
var on=function(){{var k=0;hs.forEach(function(h,i){{if(h&&h.getBoundingClientRect().top<120)k=i}});ls.forEach(function(l,i){{l.classList.toggle('here',i===k)}})}};addEventListener('scroll',on,{{passive:true}});on();}}}})();</script>
{scripts}
</body></html>'''


def check_links():
    pages = {p: p.read_text() for p in PUBLIC.rglob('*.html')}
    ids = {k: set(re.findall(r'\sid="([^"]+)"', v)) for k, v in pages.items()}
    for p, t in pages.items():
        name = p.relative_to(PUBLIC).as_posix()
        for f, frag in re.findall(r'(?:href|src)="([^"#:]*)(?:#([^"]*))?"', t):
            if f.startswith(('http', 'mailto', 'data', '/')):
                if f.startswith('/'):
                    problem(f'{name}: absolute link {f} (links must be relative)')
                continue
            target = (p.parent / f).resolve() if f else p
            if target.is_dir():
                target = target / 'index.html'
            if not target.exists():
                problem(f'{name}: broken link {f}')
            elif frag and target.suffix == '.html' and frag not in ids.get(target, ()):
                problem(f'{name}: no #{frag} in {f}')
        for u in re.findall(r'data-models=\'([^\']+)\'', t):
            for mdl in json.loads(u):
                if not (p.parent / mdl['file']).exists():
                    problem(f'{name}: viewer model {mdl["file"]} missing')


def make_pack():
    """The kit as one zip: the guide as a PDF, a parts list, a step checklist, the print files and the wiring sheet.
    Fixed dates and order, so the zip only changes when a file in it does."""
    import csv, io, zipfile
    top = f'{ROBOT.lower()}-build-kit'
    items = []
    if GUIDE_PDF.exists():
        items.append((f'{ROBOT} build guide.pdf', GUIDE_PDF.read_bytes()))
    else:
        print(f'  note: {GUIDE_PDF.relative_to(ROOT)} not made yet; run site/make_pdf.py, then build again')
    t = table('README.md', 'Parts') or ''
    rows = [[c.strip().strip('*') for c in r.strip().strip('|').split('|')] for r in t.strip().splitlines() if not re.match(r'^\|[\s:|-]+\|$', r.strip())]
    buf = io.StringIO(); csv.writer(buf).writerows(rows)
    items.append(('parts.csv', buf.getvalue().encode()))
    lines = [f'# {ROBOT} build checklist', '', f'Tick each check before the next step. The full steps: {SITE_URL}/{KIT}/', '']
    for g in GUIDES:
        lines += [f'## {g.title}', '']
        for n, (title, text) in enumerate(re.findall(r'^## ([^\n]+)\n(.*?)(?=^## |^# |\Z)', g.fill(g.body), re.S | re.M), 1):
            chk = re.search(r'^\*\*Check:\*\*\s*(.+?)(?=\n\s*\n|\n\*\*If it does not work|\Z)', text, re.S | re.M)
            lines.append(f'- [ ] {n}. {title.strip()}' + (f'\n      Check: {" ".join(chk.group(1).split())}' if chk else ''))
        lines.append('')
    items.append(('checklist.md', '\n'.join(lines).encode()))
    for f in files('out/snap/print/*.stl'):
        items.append((f'print/{f.name}', f.read_bytes()))
    items.append(('wiring_page.pdf', (ROOT / 'docs' / 'wiring_page.pdf').read_bytes()))
    items.append(('README.txt', (f'{ROBOT}: the build kit\n\nThe step-by-step guide on the web: {SITE_URL}/{KIT}/\n'
                                 f'The code and firmware: {REPO_URL}\n\n{ROBOT} is from {ORG} ({ORG_URL}). Code MIT; documents, drawings '
                                 f'and print files CC BY-SA 4.0. Building it involves lithium-ion cells, soldering and moving parts: '
                                 f'check each step with a meter and build at your own risk.\n').encode()))
    with zipfile.ZipFile(DIST / PACK, 'w', zipfile.ZIP_DEFLATED) as z:
        for name, data in items:
            info = zipfile.ZipInfo(f'{top}/{name}', date_time=(2026, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED; info.external_attr = 0o644 << 16
            z.writestr(info, data)


def public_page(pg, body, base=''):
    """A public page: no guide navigation, the signup, and links into the kit nowhere."""
    scripts = VIEWER_JS.replace('src="assets/', f'src="{base}assets/') if 'class="viewer"' in body else ''
    body = sized(body)
    canon = SITE_URL + '/' + ('' if pg.slug == 'index' else f'{pg.slug}/')
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>{html.escape(pg.title)}</title>
<meta name="description" content="{html.escape(pg.lede)}"><link rel="canonical" href="{canon}">
<meta property="og:title" content="{html.escape(pg.title)}"><meta property="og:description" content="{html.escape(pg.lede)}">
<link rel="icon" href="data:,"><link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Bricolage+Grotesque:opsz,wght@12..96,500;12..96,800&family=IBM+Plex+Sans:wght@400;500;600&family=IBM+Plex+Mono:wght@400;500&display=swap">
<link rel="stylesheet" href="{base}assets/style.css"></head>
<body>
<!-- utm_* tags on links to this page are read by the signup form's embed: no redirect here, and nothing may rewrite the address. -->
<div class="crumb"><div class="wrap"><a href="{ORG_URL}/">{ORG}</a><span aria-hidden="true">/</span><a href="{ORG_URL}/robots/">Robots</a><span aria-hidden="true">/</span><span>{ROBOT}</span></div></div>
<header class="top"><div class="wrap"><a class="brand" href="{base}index.html">{ROBOT}<span>.</span></a><nav aria-label="Pages"><a href="{base}index.html"{' aria-current="page"' if pg.slug == 'index' else ''}>The robot</a><a href="{base}guide/"{' aria-current="page"' if pg.slug == 'guide' else ''}>Get the build guide</a></nav></div></header>
<div class="wrap layout public"><aside class="rail"></aside><main>
<header><div class="eyebrow">{ORG} robot</div><h1>{html.escape(pg.title)}</h1><p class="lede">{html.escape(pg.lede)}</p></header>
{body}
</main></div>
<footer><div class="wrap layout"><div></div><div>{ROBOT} is an open robot from <a href="{ORG_URL}/">{ORG}</a>. Code, print files and firmware: <a href="{REPO_URL}">{REPO_URL.split("//")[1]}</a> ({LICENCE}).<br>
<a href="{ORG_URL}/robots/">More robots to build</a> · <a href="{ORG_URL}/">Learn robotics with {ORG}</a></div></div></footer>
{scripts}
</body></html>"""


def build_public():
    """The public pages into site/dist/, after the kit: what the robot is and does, and the signup."""
    global DIST
    DIST = PUBLIC
    (PUBLIC / 'assets').mkdir(parents=True, exist_ok=True)
    for f in ('style.css', 'viewer.js'):
        shutil.copy(SRC / f, PUBLIC / 'assets' / f)
    BUILTIN['steps'] = str(sum(g.steps for g in GUIDES))
    for src in sorted((GUIDE / 'public').glob('*.md')):
        pg = Page(src)
        base = '' if pg.slug == 'index' else '../'
        htm, _ = render_md(pg, pg.fill(pg.body), [])
        if base:   # one folder down: point the page's own assets and models up a level
            htm = re.sub(r'((?:src|href)=")(?![a-z]+:|#|/|\.\./)', r'\g<1>' + base, htm)
            htm = re.sub(r'("file": ")(?!https?:)', r'\g<1>' + base, htm)
        out = PUBLIC / ('index.html' if pg.slug == 'index' else f'{pg.slug}/index.html')
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(public_page(pg, f'<section class="prose">{htm}</section>', base))
    # The guide's old addresses (linked from other robots, lessons and posts) now lead to the signup.
    for slug in [g.slug for g in GUIDES] + [r['slug'] for r in REFS]:
        (PUBLIC / f'{slug}.html').write_text(
            f'<!doctype html><html lang="en"><head><meta charset="utf-8"><title>{ROBOT} build guide</title>'
            f'<meta name="robots" content="noindex"><link rel="canonical" href="{SITE_URL}/guide/">'
            f'<meta http-equiv="refresh" content="0; url=guide/"></head><body><p>The {ROBOT} build guide now comes by email: '
            f'<a href="guide/">get it here</a>.</p></body></html>\n')
    # No robots.txt Disallow for the kit: crawlers must fetch its pages to see their noindex.


def main():
    global HOME, GUIDES, REFS, NAV
    srcs = [Page(p) for p in sorted(GUIDE.glob('*.md')) if p.name != 'README.md']
    HOME = next(p for p in srcs if p.slug == 'index')
    GUIDES = sorted((p for p in srcs if p.order), key=lambda p: p.order)
    REFS = [r for p in [HOME] + GUIDES for r in p.refs]
    NAV = [(HOME.slug, HOME.nav)] + [(g.slug, g.nav) for g in GUIDES] + [(r['slug'], r['label']) for r in REFS]
    SITE.update({'README.md': 'index.html', **{p.path.relative_to(ROOT).as_posix(): f'{p.slug}.html' for p in srcs}})
    for r in REFS:
        for spec in r['src'].split(' + '):
            if '#' not in spec:
                SITE.setdefault(spec.strip(), f'{r["slug"]}.html')
    if PUBLIC.exists():
        shutil.rmtree(PUBLIC)
    (DIST / 'assets').mkdir(parents=True)
    for f in ('style.css', 'viewer.js'):
        shutil.copy(SRC / f, DIST / 'assets' / f)
    for pg in [HOME] + GUIDES:
        body, rail = render_home(pg) if pg is HOME else render_guide(pg)
        label = pg.nav if pg is HOME else f'Part {pg.order} · {pg.nav}'
        (DIST / f'{pg.slug}.html').write_text(page(pg.slug, pg.title, pg.lede, label, body, rail))
    for r in REFS:
        body, rail = render_ref(r)
        title = f'{r["label"]}'
        (DIST / f'{r["slug"]}.html').write_text(page(r['slug'], title, r['opts'].get('lede', ''), f'Reference · {r["label"]}', body, rail))
    make_pack()
    build_public()
    (PUBLIC / 'CNAME').write_text(SITE_URL.split('//')[1] + '\n')
    (PUBLIC / '.nojekyll').write_text('')
    check_links()
    n = sum(1 for f in PUBLIC.rglob('*') if f.is_file()); size = sum(f.stat().st_size for f in PUBLIC.rglob('*') if f.is_file())
    print(f'built the kit ({1 + len(GUIDES)} pages + {len(REFS)} reference pages, {PACK}) and the public pages, {n} files, {size / 1e6:.1f} MB -> {PUBLIC}')
    if PROBLEMS:
        print(f'\n{len(PROBLEMS)} problem(s); fix them and build again.')
        sys.exit(1)

if __name__ == '__main__':
    main()
