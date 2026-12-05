import math, sys, os
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kicadenv

kicadenv.quiet()
import pcbnew
b=pcbnew.LoadBoard(sys.argv[1]); tm=pcbnew.ToMM
ALL={pcbnew.F_Cu,pcbnew.In1_Cu,pcbnew.In2_Cu,pcbnew.B_Cu}
ZONE={z.GetNetname() for z in b.Zones()}
items=defaultdict(list)
for t in b.GetTracks():
    n=t.GetNetname()
    if t.GetClass()=="PCB_VIA":
        p=t.GetPosition(); g=((tm(p.x),tm(p.y)),(tm(p.x),tm(p.y))); lay=ALL
    else:
        s,e=t.GetStart(),t.GetEnd(); g=((tm(s.x),tm(s.y)),(tm(e.x),tm(e.y))); lay={t.GetLayer()}
    items[n].append((g,lay,tm(t.GetWidth())/2,"trk"))
for fp in b.GetFootprints():
    for p in fp.Pads():
        n=p.GetNetname()
        if not n: continue
        pos=p.GetPosition(); sz=p.GetSize(); sx,sy=tm(sz.x),tm(sz.y)
        lay={l for l in p.GetLayerSet().Seq() if l in ALL}
        cx,cy=tm(pos.x),tm(pos.y)
        if p.GetShape() in (pcbnew.PAD_SHAPE_RECT, pcbnew.PAD_SHAPE_ROUNDRECT):
            # прямоугольный пад - прямоугольником (с радиусом скругления), не капсулой:
            # дорожка, подошедшая к углу пада, иначе выглядела бы разрывом
            rr=tm(p.GetRoundRectCornerRadius()) if p.GetShape()==pcbnew.PAD_SHAPE_ROUNDRECT else 0.0
            items[n].append((("rect",cx,cy,sx/2,sy/2,math.radians(p.GetOrientationDegrees()),rr),lay,0.0,
                             "%s.%s"%(fp.GetReference(),p.GetNumber())))
            continue
        half=min(sx,sy)/2; ext=(max(sx,sy)-min(sx,sy))/2
        ang=math.radians(p.GetOrientationDegrees()+(0 if sx>=sy else 90))
        dx,dy=math.cos(ang)*ext,-math.sin(ang)*ext
        items[n].append((((cx-dx,cy-dy),(cx+dx,cy+dy)),lay,half,"%s.%s"%(fp.GetReference(),p.GetNumber())))
def sd(p,q,r,s):
    def ps(px,py,ax,ay,bx,by):
        dx,dy=bx-ax,by-ay; L=dx*dx+dy*dy
        if L==0: return math.hypot(px-ax,py-ay)
        t=max(0,min(1,((px-ax)*dx+(py-ay)*dy)/L)); return math.hypot(px-ax-t*dx,py-ay-t*dy)
    return min(ps(*p,*r,*s),ps(*q,*r,*s),ps(*r,*p,*q),ps(*s,*p,*q))
def rect_seg(R,p,q):
    """Расстояние от отрезка pq до прямоугольника R (0 - касается или внутри)."""
    _,cx,cy,hx,hy,ang,rr=R
    c,sn=math.cos(ang),math.sin(ang)
    def loc(x,y):                         # в осях пада (ось Y платы вниз, угол против часовой)
        x,y=x-cx,y-cy; return (x*c-y*sn, x*sn+y*c)
    a,b_=loc(*p),loc(*q)
    ix,iy=hx-rr,hy-rr                     # внутренний прямоугольник, скругление - радиусом
    best=1e9
    for k in range(41):
        t=k/40; x=a[0]+(b_[0]-a[0])*t; y=a[1]+(b_[1]-a[1])*t
        dx=max(abs(x)-ix,0); dy=max(abs(y)-iy,0)
        best=min(best,max(math.hypot(dx,dy)-rr,0))
    return best
def dist(A,B):
    if A[0][0]=="rect" and B[0][0]=="rect":
        return 1e9                        # пад к паду напрямую не связываем
    if A[0][0]=="rect": return rect_seg(A[0],*B[0])
    if B[0][0]=="rect": return rect_seg(B[0],*A[0])
    return sd(A[0][0],A[0][1],B[0][0],B[0][1])
bad=0
for net,its in sorted(items.items()):
    if net in ZONE: continue
    n=len(its); par=list(range(n))
    def find(x, par=par):
        while par[x]!=x: par[x]=par[par[x]]; x=par[x]
        return x
    for i in range(n):
        for j in range(i+1,n):
            if not (its[i][1]&its[j][1]): continue
            if dist(its[i],its[j]) <= its[i][2]+its[j][2]+0.02:
                a,c=find(i),find(j)
                if a!=c: par[a]=c
    comps=defaultdict(list)
    for i in range(n): comps[find(i)].append(its[i][3])
    if len(comps)>1:
        bad+=1
        print("РАЗРЫВ:",net)
        for k,(root,mem) in enumerate(comps.items()):
            print("   группа%d:"%k, [m for m in mem if m!="trk"] or "(только дорожки)")
print("несвязных цепей:", bad)
