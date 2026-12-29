"""Offline CAD viewer using the existing project's renderer and vehicle meshes."""
from pathlib import Path
import json
from .build import HERE, DROP, CASE, RAIL, b, c, base, design

def write(new):
    original = (base.HERE/'index.html').read_text('utf8')
    library = original.split('<script>',1)[1].split('</script>',1)[0]
    software = original[original.index('function softwareRenderer()'):original.index('function initialize()')]
    source = json.loads(original.split('id="model">',1)[1].split('</script>',1)[0])
    meshes = []
    for d in source:
        if d['n'] in DROP:
            continue
        if d['g'] in ('arm','drive','pd','roots','wire','pdb','board','inserts','mag','dd','bolts','buck','lead','mks'):
            continue
        d['c'] = {'pi':'#83a99f','frame':'#b9c8d2','fork':'#d1dae0','pack':'#adbfce',
                  'can':'#8babb3','drawer':'#738c9f','gate':'#9aafbf'}.get(d['g'],'#839cb0')
        if d['g']=='aux':
            d['g']='hardware'
        elif d['g']!='lid':
            d['g']='vehicle'
        meshes.append(d)
    for k,g in new.items():
        group,color = (('rail','#12938e') if k==RAIL else
            ('case','#ed942d') if k==CASE else ('usb','#e85436') if k.startswith('USB') else
            ('keeper','#234e79') if k.startswith('XI-02') else
            ('cap','#c0cbd3') if k.startswith('Cap M2') else
            ('insert','#dcb36c') if k.startswith('Insert') else ('hardware','#718ca6'))
        meshes.append(dict(n=k,g=group,c=color,**b.mesh(g)))
    payload = json.dumps(meshes,ensure_ascii=False,separators=(',',':')).replace('<',r'\u003c')
    page = (HERE/'view.in').read_text('utf8')
    page = page.replace('@@SOFTWARE@@',software).replace('@@LIB@@',library).replace('@@DATA@@',payload)
    (HERE/'index.html').write_text(page,'utf8')

if __name__=='__main__':
    write(design(dict(c.leaves(base.STEP))))
