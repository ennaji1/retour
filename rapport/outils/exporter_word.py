"""Export Word : équations éditables, schémas rendus depuis les sources LaTeX."""
from pathlib import Path
import re,subprocess,os
R=Path(__file__).resolve().parents[1];W=R/'word';W.mkdir(exist_ok=True)
s=(R/'chapitre_retour_station.tex').read_text()+'\n'+(R/'annexes_calibration.tex').read_text()
aux=(R/'main.aux').read_text();refs=dict(re.findall(r'\\newlabel\{([^}]+)\}\{\{([^}]+)\}',aux))
s=re.sub(r'\\(?:eqref|ref)\{([^}]+)\}',lambda m:refs.get(m[1],'?'),s)
s=re.sub(r'\\src\{([^}]+)\}',lambda m:r'\par\textit{Implémentation : '+m[1].replace('_',r'\_')+r'}\par',s)
pre=(R/'preambule_retour_station.tex').read_text();pre=pre[:pre.find('\\pagestyle')]
# Les styles TikZ sont définis après le style de page dans le préambule.
pre+='\n'+next(x for x in (R/'preambule_retour_station.tex').read_text().splitlines() if x.startswith(r'\tikzset'))
def tikz(m):
 i=len(list(W.glob('schema_*.tex')))+1;p=W/f'schema_{i}.tex';p.write_text('\\documentclass[12pt]{standalone}\n'+pre+'\n\\begin{document}\n'+m[0]+'\n\\end{document}')
 subprocess.run(['pdflatex','-interaction=nonstopmode','-halt-on-error',p.name],cwd=W,stdout=subprocess.DEVNULL,check=True)
 subprocess.run(['pdftoppm','-singlefile','-scale-to','1800','-png',str(p.with_suffix('.pdf')),str(p.with_suffix(''))],check=True)
 return '\\includegraphics[width=\\textwidth]{'+str(p.with_suffix('.png'))+'}'
# Réexécutions déterministes.
for p in W.glob('schema_*'):p.unlink()
s=re.sub(r'\\begin\{tikzpicture\}[\s\S]*?\\end\{tikzpicture\}',tikz,s)
def fig(m):
 p=R/'figures'/m[1]
 if p.suffix=='.pdf':
  q=W/p.with_suffix('.png').name;subprocess.run(['pdftoppm','-singlefile','-scale-to','1800','-png',str(p),str(q.with_suffix(''))],check=True);p=q
 return '\\begin{figure}\\centering\\includegraphics[width=\\textwidth]{'+str(p)+'}\\caption{'+m[3]+'}\\end{figure}'
s=re.sub(r'\\fig\{([^}]+)\}\{([^}]+)\}\{([^{}]*(?:\{[^{}]*\}[^{}]*)*)\}\{([^}]+)\}',fig,s)
s=s.replace('\\FloatBarrier','').replace('\\hypersetup','')
(W/'export.tex').write_text('\\documentclass{report}\n\\usepackage{amsmath,amssymb,graphicx}\n\\newcommand{\\R}{\\mathbb R}\n\\newcommand{\\wrap}{\\operatorname{wrap}}\n\\newcommand{\\sat}{\\operatorname{sat}}\n\\begin{document}\n'+s+'\n\\end{document}')
subprocess.run(['pandoc',str(W/'export.tex'),'-f','latex','-t','docx','-s','-o',str(R/'Retour_station_editable.docx')],check=True)
from docx import Document
from docx.shared import Pt,Mm,RGBColor
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.text import WD_TAB_ALIGNMENT
from docx.oxml import OxmlElement,parse_xml
from docx.oxml.ns import qn
p=R/'Retour_station_editable.docx';d=Document(p)
for sec in d.sections:
 sec.top_margin=sec.bottom_margin=sec.left_margin=sec.right_margin=Mm(23)
 sec.page_width=Mm(210);sec.page_height=Mm(297)
for sec in d.sections:
 header=sec.header.paragraphs[0];header.text='Guide Intelligent\tRetour autonome à la station'
 header.paragraph_format.tab_stops.add_tab_stop(Mm(164),WD_TAB_ALIGNMENT.RIGHT)
 for run in header.runs:run.font.size=Pt(10)
 foot=sec.footer.paragraphs[0];foot.alignment=1
 field=OxmlElement('w:fldSimple');field.set(qn('w:instr'),'PAGE');foot._p.append(field)
for st in d.styles:
 if st.type==1:
  st.font.name='Times New Roman';st.font.size=Pt(12)
  st.paragraph_format.space_after=Pt(6)
  col=st.font._element.get_or_add_rPr();el=OxmlElement('w:color');el.set(qn('w:val'),'auto');col.append(el)
for name,size,color in [('Title',22,'13522E'),('Heading 1',22,'13522E'),('Heading 2',16,'212B33'),('Heading 3',13.33,'1F774A')]:
 st=d.styles[name] if name in d.styles else d.styles.add_style(name,WD_STYLE_TYPE.PARAGRAPH);st.font.size=Pt(size);st.font.bold=True;st.font.color.rgb=RGBColor.from_string(color)
# Numérotation explicite du chapitre autonome et des légendes.
chapter='7';section=subsection=figcount=0;first=True
for para in d.paragraphs:
 name=para.style.name
 if name=='Heading 1':
  if first:para.text='7 — '+para.text;first=False
  elif 'calibration' in para.text.lower():chapter='A';section=subsection=0;para.text='A — '+para.text
 elif name=='Heading 2':
  section+=1;subsection=0;para.text=f'{chapter}.{section}  '+para.text
 elif name=='Heading 3':
  subsection+=1;para.text=f'{chapter}.{section}.{subsection}  '+para.text
 elif name=='Image Caption':
  figcount+=1;para.text=f'Figure 7.{figcount} — '+para.text
for sh in d.inline_shapes:
 if sh.width>Mm(164):r=Mm(164)/sh.width;sh.width=int(sh.width*r);sh.height=int(sh.height*r)
for table in d.tables:
 for row in table.rows:
  for cell in row.cells:
   for para in cell.paragraphs:
    for run in para.runs:run.font.size=Pt(10.5)
d.save(p)
# Variante sombre explicite pour les lecteurs qui ne suivent pas le thème Office.
for st in d.styles:
 if st.type==1:st.font.color.rgb=RGBColor.from_string('E7ECEF')
for name in ['Title','Heading 1','Heading 3']:d.styles[name].font.color.rgb=RGBColor.from_string('8DD0AE')
bg=OxmlElement('w:background');bg.set(qn('w:color'),'181C20');d._element.insert(0,bg)
for para in d.paragraphs:
 display=bool(para._p.xpath('.//m:oMathPara'))
 if display:
  pp=para._p.get_or_add_pPr();shade=OxmlElement('w:shd');shade.set(qn('w:fill'),'E8F0EA');pp.append(shade)
  for run in para.runs:run.font.color.rgb=RGBColor.from_string('212B33')
 for math_run in para._p.xpath('.//m:r'):
  rp=math_run.find(qn('w:rPr'))
  if rp is None:rp=OxmlElement('w:rPr');math_run.insert(0,rp)
  color=OxmlElement('w:color');color.set(qn('w:val'),'212B33' if display else 'E7ECEF');rp.append(color)
for sec in d.sections:sec.header.paragraphs[0]._p.append(parse_xml('<w:r xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" xmlns:v="urn:schemas-microsoft-com:vml" xmlns:w10="urn:schemas-microsoft-com:office:word"><w:pict><v:rect id="FondSombre" style="position:absolute;margin-left:0;margin-top:0;width:595.3pt;height:841.9pt;z-index:-251654144;mso-position-horizontal-relative:page;mso-position-vertical-relative:page" fillcolor="#181C20" stroked="f"><w10:wrap type="none"/></v:rect></w:pict></w:r>'))
d.save(R/'Retour_station_sombre.docx')
print('Word généré, équations éditables conservées.')
