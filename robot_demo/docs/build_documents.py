"""Render the two local Markdown manuals to HTML and editable Word copies."""
from pathlib import Path
import html
import re
import markdown
from lxml import html as lh
from docx import Document
from docx.shared import Cm, Pt, RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.opc.constants import RELATIONSHIP_TYPE as RT


ROOT = Path(__file__).resolve().parent
CSS = '''body{font:16px/1.8 system-ui,"Noto Sans CJK SC",sans-serif;color:#1c2b39;background:#eef2f5;margin:0}main{box-sizing:border-box;max-width:1120px;margin:32px auto;padding:42px;background:white;border-top:6px solid #156e87}h1,h2,h3{line-height:1.4;color:#12475d}h2{border-bottom:1px solid #dae4e9;padding-bottom:10px;margin-top:36px}table{width:100%;border-collapse:collapse;font-size:14px;table-layout:auto;margin:20px 0}th,td{border:1px solid #ccd9e0;padding:9px;vertical-align:top;overflow-wrap:anywhere}th{background:#eaf2f6;text-align:left}pre{background:#f3f6f8;padding:16px;border-left:3px solid #2d7c95;white-space:pre-wrap;overflow-wrap:anywhere;font:13px/1.65 monospace}code{font-family:monospace;overflow-wrap:anywhere}a{color:#086c96}li{margin:7px 0}@media(max-width:650px){main{padding:18px;margin:0}table{font-size:12px}th,td{padding:5px}h1{font-size:26px}}@media print{body{background:white;font-size:10pt}main{margin:0;padding:0;border:0}pre{font-size:8pt}h2,h3{break-after:avoid}tr{break-inside:avoid}}'''


def inline(paragraph, element):
    if element.text:
        paragraph.add_run(element.text)
    for child in element:
        text = ''.join(child.itertext())
        if child.tag == 'a':
            link = OxmlElement('w:hyperlink')
            link.set(qn('r:id'), paragraph.part.relate_to(child.get('href'), RT.HYPERLINK, is_external=True))
            run = OxmlElement('w:r'); prop = OxmlElement('w:rPr')
            color = OxmlElement('w:color'); color.set(qn('w:val'), '086C96'); prop.append(color)
            run.append(prop); value = OxmlElement('w:t'); value.text = text; run.append(value); link.append(run)
            paragraph._p.append(link)
        elif child.tag == 'br': paragraph.add_run().add_break()
        else:
            run = paragraph.add_run(text)
            run.bold = child.tag in ('strong','b')
            if child.tag == 'code': run.font.name = 'DejaVu Sans Mono'; run.font.size = Pt(8.5)
        if child.tail: paragraph.add_run(child.tail)


def convert(path):
    body = markdown.markdown(path.read_text(), extensions=['tables','fenced_code','sane_lists'])
    path.with_suffix('.html').write_text('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>'+html.escape(path.stem)+'</title><style>'+CSS+'</style><main>'+body+'</main></html>')
    doc = Document(); sec = doc.sections[0]
    sec.page_height = Cm(29.7); sec.page_width = Cm(21)
    sec.top_margin = sec.bottom_margin = Cm(1.7)
    sec.left_margin = sec.right_margin = Cm(1.7)
    normal = doc.styles['Normal']; normal.font.name = 'Noto Sans CJK SC'; normal.font.size = Pt(10)
    normal.element.rPr.rFonts.set(qn('w:eastAsia'),'Noto Sans CJK SC')
    normal.paragraph_format.space_after = Pt(6)
    for name,size in [('Title',22),('Heading 1',18),('Heading 2',14),('Heading 3',11.5)]:
        style=doc.styles[name];style.font.name='Noto Sans CJK SC';style.font.size=Pt(size)
        style.font.color.rgb=RGBColor.from_string('12475D')
        style.element.rPr.rFonts.set(qn('w:eastAsia'),'Noto Sans CJK SC')
    header=sec.header.paragraphs[0];header.text='iNex 机器人 · 操作与相机标定资料'
    header.runs[0].font.size=Pt(8)
    footer=sec.footer.paragraphs[0];footer.alignment=2
    footer.add_run('2026-12-16  |  ')
    field=OxmlElement('w:fldSimple');field.set(qn('w:instr'),'PAGE');footer._p.append(field)
    tree=lh.fragment_fromstring(body,create_parent='div')
    for element in tree:
        tag=element.tag
        if tag in ('h1','h2','h3'):
            doc.add_heading(element.text_content(),level=int(tag[1]))
        elif tag=='p': inline(doc.add_paragraph(),element)
        elif tag=='pre':
            paragraph=doc.add_paragraph();paragraph.paragraph_format.space_after=Pt(10)
            run=paragraph.add_run(element.text_content());run.font.name='DejaVu Sans Mono';run.font.size=Pt(7.8)
        elif tag in ('ul','ol'):
            for li in element:
                paragraph=doc.add_paragraph(style='List Bullet' if tag=='ul' else 'List Number')
                inline(paragraph,li)
        elif tag=='table':
            rows=element.xpath('.//tr');n=max(len(r) for r in rows)
            table=doc.add_table(rows=0,cols=n);table.style='Table Grid';table.autofit=True
            for i,row in enumerate(rows):
                cells=table.add_row().cells
                for cell,item in zip(cells,row):
                    inline(cell.paragraphs[0],item)
                    for run in cell.paragraphs[0].runs:
                        run.font.size=Pt(8 if n>=5 else 8.5)
                        if i==0:run.bold=True
                if i==0:
                    repeat=OxmlElement('w:tblHeader');table.rows[-1]._tr.get_or_add_trPr().append(repeat)
            doc.add_paragraph()
    doc.save(path.with_suffix('.docx'))
    print(path.with_suffix('.docx').name)


if __name__=='__main__':
    for path in ROOT.glob('iNex*.md'): convert(path)
