"""Print the kit's three guides into one PDF for the build-kit zip: site/pack/teeter-build-guide.pdf.

    python site/build_site.py      # the kit pages first
    python site/make_pdf.py        # needs Google Chrome
    python site/build_site.py      # again, so the zip carries the new PDF

Run it when a guide changes, then commit the PDF. It is kept out of the builder because Chrome stamps
every PDF with the time it was made, and the zip should change only when its content does.
"""
import pathlib, re, shutil, subprocess, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
KIT = ROOT / 'site' / 'dist' / 'kit'
OUT = ROOT / 'site' / 'pack' / 'teeter-build-guide.pdf'
PARTS = ('build', 'pid', 'rl')
CHROME = next((c for c in ('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
                           shutil.which('google-chrome') or '', shutil.which('chromium') or '') if c and pathlib.Path(c).exists()), None)


def main():
    if not CHROME:
        sys.exit('Google Chrome not found')
    missing = [p for p in PARTS if not (KIT / f'{p}.html').exists()]
    if missing:
        sys.exit(f'build the site first: no {", ".join(missing)} in {KIT}')
    head = re.search(r'<head>.*?</head>', (KIT / 'build.html').read_text(), re.S).group(0)
    mains = []
    for p in PARTS:
        m = re.search(r'<main[^>]*>(.*?)</main>', (KIT / f'{p}.html').read_text(), re.S).group(1)
        m = re.sub(r'<div class="pager">.*?</div>', '', m, flags=re.S)
        mains.append(f'<main style="break-before:page">{m}</main>')
    cover = ('<main><h1 style="font-size:2.6rem;margin-top:30vh">The Teeter build guide</h1>'
             '<p class="lede">Build it, balance it with a PID, then teach it to balance. Each step is one thing to do and one '
             'check that it worked: do not start the next step until the check passes.</p>'
             '<p>The same guide on the web, with the reference pages and the 3D viewer: https://teeter.buildrobotz.com/kit/</p></main>')
    tmp = KIT / '_print.html'
    tmp.write_text(f'<!doctype html><html lang="en">{head}<body><div class="wrap">{cover}{"".join(mains)}</div></body></html>')
    OUT.parent.mkdir(parents=True, exist_ok=True)
    try:
        subprocess.run([CHROME, '--headless=new', '--disable-gpu', '--no-pdf-header-footer', '--virtual-time-budget=10000',
                        f'--print-to-pdf={OUT}', tmp.as_uri()], check=True, capture_output=True, timeout=180)
    finally:
        tmp.unlink(missing_ok=True)
    print(f'{OUT.relative_to(ROOT)}: {OUT.stat().st_size / 1e6:.1f} MB')


if __name__ == '__main__':
    main()
