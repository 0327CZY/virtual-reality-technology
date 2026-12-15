from pathlib import Path
import json,re,zipfile
out=Path(__file__).resolve().parent
root=out.parents[1]
def read(p):return json.loads((root/p).read_text(encoding='utf8'))
def save(name,lines):
 s='\n'.join(lines)
 (out/(name+'.tex')).write_text(s,encoding='utf8')
def start():return [r'\par\begingroup\centering'+r'\begin{tikzpicture}[x=1cm,y=1cm,font=\small]']
def end(n,l):save(n,l+[r'\end{tikzpicture}\par\endgroup'])
def line(x,y):return f'({x:.3f},{y:.3f})'
for multi in [False,True]:
 d=read('report/data/'+('cooperative' if multi else 'baseline')+'_trajectories.json')
 labels=['P2R','独立规划','联合规划'] if multi else ['无重定向','S2C','S2O','P2R','ARC','APF-S2T']
 l=start()
 for i,(key,m) in enumerate(d['methods'].items()):
  x=.4+i%3*5.55;y=-(i//3)*5.15
  l.append(r'\begin{scope}[shift={'+line(x,y)+'}]')
  l.append(r'\node[ink] at (2.25,4.86){'+labels[i]+r'\quad '+str(len(m['events']))+' 次};')
  l.append(r'\draw[rulegray,fill=ink!2](0,0) rectangle (4.5,4.5);')
  if not multi:l.append(r'\fill[rulegray](1.929,1.607) rectangle (2.893,2.893);')
  def scale(v):return (v-5)*4.5/8 if multi else v*4.5/14
  def pt(p):return line(scale(p['x']),scale(p['y']))
  for j,u in enumerate(m['users']):
   pts=[]
   for p in u['physical_trajectory']:
    if not pts or pts[-1]!=pt(p):pts.append(pt(p))
   color=['blue!70!ink','sea','violet'][j]
   l.append(r'\draw['+color+r',line width=.85pt,line join=round]'+'--'.join(pts)+';')
   l.append(r'\fill['+color+']'+pts[0]+' circle(1.6pt);')
   l.append(r'\node[draw='+color+',fill=white,inner sep=1.4pt] at '+pts[-1]+' {};')
  for e in m['events']:l.append(r'\draw[rust,line width=1pt]'+pt(e)+' circle(2.2pt);')
  l.append(r'\end{scope}')
 end('crossing' if multi else 'baseline',l)
data=read('report/data/verified_summary.json')['independent24']['methods']
l=start()
for i,(k,n) in enumerate(zip(['none','s2c','arc','s2o','p2r','apf_s2t'],['无重定向','S2C','ARC','S2O','P2R','APF-S2T'])):
 v=data[k]['resets'];y=-i*.52
 l.append(r'\node[anchor=east] at '+line(2.3,y)+'{'+n+'};')
 l.append(r'\fill['+('sea' if i==5 else 'ink!65')+']'+line(2.45,y-.125)+' rectangle '+line(2.45+v*.09,y+.125)+';')
 l.append(r'\node[right] at '+line(2.45+v*.09,y)+'{'+str(v)+'};')
end('totals',l)
l=start()
for i,(k,n,c) in enumerate([('p2r','P2R','ink'),('p2r_smooth','EMA','rust'),('p2r_continuous','连续曲率','sea')]):
 d=read('report/data/signal.json')[k]
 y=-i*1.18
 l.append(r'\node[left] at '+line(2,y)+'{'+n+'};')
 for z,label in [(.42,'K'),(-.42,'-K')]:
  l.append(r'\draw[rulegray]'+line(2.25,y+z)+'--'+line(15.2,y+z)+r' node[right,ink,font=\scriptsize]{$'+label+'$};')
 prev=None
 for g in d['users'][0]['gains']:
  t=g['frame']*d['dt']
  if t<15 or t>35 or not g.get('applied',True) or g['mode']!='walk' or g['frame'] in {e['frame'] for e in d['events']}:prev=None;continue
  p=line(2.25+(t-15)*.6475,y+.42*g['curvature']*7.5)
  if prev:l.append(r'\draw['+c+',semithick]'+prev+'--'+p+';')
  prev=p
for i in range(5):l.append(r'\node[font=\scriptsize] at '+line(2.25+i*3.2375,-3.1)+'{'+str(15+5*i)+' s};')
end('signal',l)
l=start()
for i in [1,2,3]:l.append(r'\draw[rulegray](2,'+str(i)+r') node[left,ink]{0.0'+str(i)+'}--(15,'+str(i)+');')
l.append(r'\draw[ink](2,3.2)--(2,.45)--(15,.45);\node at (.35,1.9){$V$};')
for x in [88,90,92,94,96,98]:l.append(r'\node[below] at '+line(2+1.1*(x-88),.45)+'{'+str(x)+'};')
l.append(r'\node at (14.65,.15){重置次数};')
for k,n,c in [('p2r','P2R','ink'),('p2r_continuous','连续曲率','rust'),('p2r_predictive','预测曲率','sea')]:
 v=data[k];l.append(r'\fill['+c+']'+line(2+1.1*(v['resets']-88),100*v['curvature_tv_per_virtual_m'])+' circle(2.3pt) node[right=3pt]{'+n+'};')
end('trade',l)
bib=(root/'report/references.bib').read_text(encoding='utf8')
refs=[]
for i,(key,name,venue) in enumerate([('hodgson2013','Hodgson and Bachmann','IEEE TVCG'),('thomas2019','Thomas and Suma Rosenberg','IEEE VR'),('williams2021arc','Williams et al','IEEE TVCG'),('chen2024apfs2t','Chen et al','IEEE TVCG'),('hirt2024','Hirt et al','Frontiers in Virtual Reality')],1):
 entry=bib.split('{'+key+',')[1].split('@')[0]
 title=re.search(r'(?m)^\s*title\s*=\s*\{(.*)\},',entry)[1]
 refs.append(r'\par\noindent ['+str(i)+'] '+name+'. '+title+'. '+venue+', '+re.search(r'\d{4}',key)[0]+'.')
save('refs',refs)
(out/'latexmkrc').write_text('$pdf_mode = 5;\n')
with zipfile.ZipFile(out.parent/'RDW-structured.zip','w',zipfile.ZIP_DEFLATED) as z:
 for p in [*out.glob('*.tex'),out/'latexmkrc']:
  s=p.read_text(encoding='utf-8-sig')
  assert s.count('{')==s.count('}'),p
  z.writestr(p.name,s.encode())
