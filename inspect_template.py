from docx import Document
from pathlib import Path
import sys
sys.stdout.reconfigure(encoding='utf-8')

p = Path('H4822_reference.docx')
d = Document(p)
print('sections', len(d.sections), 'paras', len(d.paragraphs), 'tables', len(d.tables), 'inline_shapes', len(d.inline_shapes))
for i, s in enumerate(d.sections):
    print('SECTION', i, 'page', s.page_width.cm, s.page_height.cm, 'margins', s.top_margin.cm, s.bottom_margin.cm, s.left_margin.cm, s.right_margin.cm, 'header', s.header_distance.cm, 'footer', s.footer_distance.cm)
print('STYLES')
for n in ['Normal', 'Title', 'Heading 1', 'Heading 2', 'Heading 3', 'Caption']:
    st = d.styles[n]
    print(n, 'font', st.font.name, 'size', st.font.size.pt if st.font.size else None, 'bold', st.font.bold, 'color', str(st.font.color.rgb) if st.font.color and st.font.color.type else None, 'before', st.paragraph_format.space_before.pt if st.paragraph_format.space_before else None, 'after', st.paragraph_format.space_after.pt if st.paragraph_format.space_after else None, 'line', st.paragraph_format.line_spacing, 'first', st.paragraph_format.first_line_indent.cm if st.paragraph_format.first_line_indent else None, 'left', st.paragraph_format.left_indent.cm if st.paragraph_format.left_indent else None)
print('PARAGRAPHS')
for i, p in enumerate(d.paragraphs[:50]):
    txt = p.text.replace('\n', ' / ')
    if txt.strip():
        runs = []
        for r in p.runs[:3]:
            runs.append((r.text[:20], r.font.name, r.font.size.pt if r.font.size else None, r.bold, r.italic, str(r.font.color.rgb) if r.font.color and r.font.color.type else None))
        print(i, 'style=', p.style.name, 'align=', p.alignment, 'before=', p.paragraph_format.space_before.pt if p.paragraph_format.space_before else None, 'after=', p.paragraph_format.space_after.pt if p.paragraph_format.space_after else None, 'line=', p.paragraph_format.line_spacing, 'first=', p.paragraph_format.first_line_indent.cm if p.paragraph_format.first_line_indent else None, 'text=', txt[:100], 'runs=', runs)
print('FOOTERS')
for s in d.sections:
    for p in s.footer.paragraphs:
        if p.text.strip() or p._p.xpath('.//w:fldChar'):
            print('footer', p.text, 'align', p.alignment, 'style', p.style.name)
print('TABLES')
for ti, t in enumerate(d.tables[:5]):
    print('table', ti, 'rows', len(t.rows), 'cols', len(t.columns))
    for r in t.rows[:2]:
        print([c.text[:40] for c in r.cells])
