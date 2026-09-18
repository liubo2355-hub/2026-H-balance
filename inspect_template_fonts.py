from zipfile import ZipFile
from lxml import etree
from pathlib import Path
import sys
sys.stdout.reconfigure(encoding='utf-8')

ns = {'w': 'http://schemas.openxmlformats.org/wordprocessingml/2006/main', 'a': 'http://schemas.openxmlformats.org/drawingml/2006/main'}
with ZipFile(Path('H4822_reference.docx')) as z:
    styles = etree.fromstring(z.read('word/styles.xml'))
    theme = etree.fromstring(z.read('word/theme/theme1.xml'))
    doc = etree.fromstring(z.read('word/document.xml'))
    print('style fonts')
    for sid in ['Normal','Heading1','Heading2','Heading3','Footer']:
        el = styles.xpath(f".//w:style[@w:styleId='{sid}']", namespaces=ns)
        if not el: continue
        print(sid, etree.tostring(el[0], encoding='unicode')[:800])
    print('theme major/minor eastAsia')
    for path in [".//a:themeElements/a:fontScheme/a:majorFont/a:ea", ".//a:themeElements/a:fontScheme/a:minorFont/a:ea"]:
        el=theme.xpath(path,namespaces=ns)
        print(path, [e.get('typeface') for e in el])
    paras=doc.xpath('.//w:body/w:p',namespaces=ns)
    for i in [1,2,3,4,5,6,8,9,10,11,12,13,17,19,21,43]:
        if i>=len(paras): continue
        p=paras[i]
        print('P',i,'text', ''.join(p.xpath('.//w:t/text()',namespaces=ns))[:50])
        for r in p.xpath('./w:r',namespaces=ns)[:3]:
            print(' RPR', etree.tostring(r.find('w:rPr',namespaces=ns),encoding='unicode') if r.find('w:rPr',namespaces=ns) is not None else None)
