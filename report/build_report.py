#!/usr/bin/env python3
"""Build the final report: report.src.html -> build/report.html -> Team7_Final_Report.pdf.

    python3 report/build_report.py            # HTML + PDF (needs Firefox and poppler-utils' pdfinfo)
    python3 report/build_report.py --html     # HTML only

Source conventions (report.src.html):
  inline math      \\( ... \\)                      LaTeX, converted to MathML (docutils.utils.math.latex2mathml)
  display math     <eq id="eq-name"> ... </eq>     numbered; <eq> without id is unnumbered; '&' and '\\\\' align lines
  citations        <cite>key1,key2</cite>          -> [1, 2], numbered by first use, keys in references.json
  cross-references <ref to="fig-x"/>               figures "Fig. n", tables "Table n", equations "(n)", sections "Sec. n"
  sections         <h2 id="sec-x">, <h3 id=...>    numbered 1, 1.1, ...
  figures/tables   <figure id="fig-x">..<figcaption>, <table id="tab-x"><caption>..   numbered
The PDF is printed by headless Firefox (tools/ff_print_pdf.py); page numbers are stamped with Ghostscript if present.
"""
import argparse
import html
import json
import os
import re
import shutil
import subprocess
import sys

from docutils.utils.math import latex2mathml

HERE = os.path.dirname(os.path.abspath(__file__))


def tex(src, block):
    src = src.strip()
    try:
        m = latex2mathml.tex2mathml(src, inline=not block)
    except Exception as exc:
        sys.exit('math error in %r: %s' % (src[:80], exc))
    return m


def build(src):
    # ---- strip comments
    src = re.sub(r'<!--.*?-->', '', src, flags=re.S)
    labels = {}

    # ---- sections
    counters = [0, 0, 0]

    def sec(m):
        level = int(m.group(1))
        attrs, title = m.group(2), m.group(3)
        if 'nonum' in attrs:
            return '<h%d%s>%s</h%d>' % (level, attrs.replace(' nonum', ''), title, level)
        i = level - 2
        counters[i] += 1
        for j in range(i + 1, 3):
            counters[j] = 0
        num = '.'.join(str(c) for c in counters[:i + 1])
        idm = re.search(r'id="([^"]+)"', attrs)
        if idm:
            labels[idm.group(1)] = ('Sec. ' + num, num)
        return '<h%d%s><span class="secnum">%s</span>%s</h%d>' % (level, attrs, num, title, level)
    src = re.sub(r'<h([234])([^>]*)>(.*?)</h\1>', sec, src, flags=re.S)

    # ---- figures and tables
    nfig, ntab = [0], [0]

    def fig(m):
        nfig[0] += 1
        labels[m.group(1)] = ('Fig. %d' % nfig[0], str(nfig[0]))
        body = m.group(2).replace('<figcaption>', '<figcaption><b>Figure %d.</b> ' % nfig[0], 1)
        return '<figure id="%s"%s</figure>' % (m.group(1), body)
    src = re.sub(r'<figure id="([^"]+)"(.*?)</figure>', fig, src, flags=re.S)

    def tab(m):
        ntab[0] += 1
        labels[m.group(1)] = ('Table %d' % ntab[0], str(ntab[0]))
        body = m.group(2).replace('<caption>', '<caption><b>Table %d.</b> ' % ntab[0], 1)
        return '<table id="%s"%s</table>' % (m.group(1), body)
    src = re.sub(r'<table id="([^"]+)"(.*?)</table>', tab, src, flags=re.S)

    # ---- display equations
    neq = [0]

    def eq(m):
        attrs, body = m.group(1), m.group(2)
        idm = re.search(r'id="([^"]+)"', attrs)
        mml = tex(body, True)
        if idm:
            neq[0] += 1
            labels[idm.group(1)] = ('(%d)' % neq[0], str(neq[0]))
            return ('<div class="eq" id="%s"><div class="eqbody">%s</div><div class="eqno">(%d)</div></div>'
                    % (idm.group(1), mml, neq[0]))
        return '<div class="eq"><div class="eqbody">%s</div><div class="eqno"></div></div>' % mml
    src = re.sub(r'<eq([^>]*)>(.*?)</eq>', eq, src, flags=re.S)

    # ---- inline math
    src = re.sub(r'\\\((.*?)\\\)', lambda m: tex(m.group(1), False), src, flags=re.S)

    # ---- citations
    refs = json.load(open(os.path.join(HERE, 'references.json')))
    order = []

    def cite(m):
        keys = [k.strip() for k in m.group(1).split(',')]
        nums = []
        for k in keys:
            if k not in refs:
                sys.exit('unknown citation key %s' % k)
            if k not in order:
                order.append(k)
            nums.append(order.index(k) + 1)
        nums.sort()
        parts, i = [], 0
        while i < len(nums):                                   # 1, 2, 3 -> 1–3
            j = i
            while j + 1 < len(nums) and nums[j + 1] == nums[j] + 1:
                j += 1
            parts.append(str(nums[i]) if j - i < 2 else '%d–%d' % (nums[i], nums[j]))
            if j - i == 1:
                parts.append(str(nums[j]))
            i = j + 1
        return '<span class="cite">[%s]</span>' % ', '.join(parts)
    src = re.sub(r'<cite>(.*?)</cite>', cite, src)
    bib = '\n'.join('<li id="ref-%s"><span class="bibno">[%d]</span> %s</li>' % (k, i + 1, refs[k])
                    for i, k in enumerate(order))
    src = src.replace('<bibliography/>', '<ol class="bib">%s</ol>' % bib)
    unused = sorted(set(refs) - set(order))
    if unused:
        print('note: uncited references:', ', '.join(unused))

    # ---- cross-references
    def ref(m):
        k = m.group(1)
        if k not in labels:
            sys.exit('unknown label %s' % k)
        return '<a class="xref" href="#%s">%s</a>' % (k, labels[k][0])
    src = re.sub(r'<ref to="([^"]+)"\s*/>', ref, src)
    src = re.sub(r'<refn to="([^"]+)"\s*/>', lambda m: labels[m.group(1)][1], src)
    return src, dict(figures=nfig[0], tables=ntab[0], equations=neq[0], references=len(order))


def stamp_page_numbers(pdf):
    gs = shutil.which('gs')
    if not gs:
        return
    tmp = pdf + '.tmp.pdf'
    ps = ('<< /EndPage { exch pop 0 eq { gsave /NimbusRoman-Regular findfont 8.5 scalefont setfont '
          'currentpagedevice /PageSize get aload pop pop 2 div 26 moveto '
          '/PN where { pop /PN PN 1 add def } { /PN 1 def } ifelse '
          'PN 20 string cvs dup stringwidth pop 2 div neg 0 rmoveto show grestore true } { false } ifelse } bind >> '
          'setpagedevice')
    r = subprocess.run([gs, '-q', '-dNOPAUSE', '-dBATCH', '-dSAFER', '-sDEVICE=pdfwrite', '-dCompatibilityLevel=1.6',
                        '-dPDFSETTINGS=/prepress', '-o', tmp, '-c', ps, '-f', pdf], capture_output=True, text=True)
    if r.returncode == 0 and os.path.getsize(tmp) > 1000:
        os.replace(tmp, pdf)
    else:
        print('page numbers not stamped:', r.stderr[-400:])
        if os.path.exists(tmp):
            os.remove(tmp)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--html', action='store_true', help='HTML only')
    ap.add_argument('--out', default=os.path.join(HERE, 'Team7_Final_Report.pdf'))
    a = ap.parse_args()
    src = open(os.path.join(HERE, 'report.src.html'), encoding='utf-8').read()
    out, stats = build(src)
    os.makedirs(os.path.join(HERE, 'build'), exist_ok=True)
    out_html = os.path.join(HERE, 'build', 'report.html')
    out = out.replace('src="figures/', 'src="../figures/').replace('href="report.css"', 'href="../report.css"')
    open(out_html, 'w', encoding='utf-8').write(out)
    print('built', os.path.relpath(out_html), stats)
    if a.html:
        return
    subprocess.run([sys.executable, os.path.join(HERE, 'tools', 'ff_print_pdf.py'), out_html, a.out], check=True)
    stamp_page_numbers(a.out)
    if shutil.which('pdfinfo'):
        info = subprocess.run(['pdfinfo', a.out], capture_output=True, text=True).stdout
        print([l for l in info.splitlines() if l.startswith('Pages')][0])


if __name__ == '__main__':
    main()
