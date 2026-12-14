from pathlib import Path
d=Path(__file__).resolve().parent
src=(d.parent/'tail17/gen.py').read_text()
src=src.replace('dest=d','dest=Path(__file__).parent.parent/"access17"').replace("'tail_mesh.npz'","'slotB.npz'")
src=src.replace(" emit(k+'Foot',",''' if s==-1:
  theta=math.asin(36./82.5)
  cross=mv(smoothbox(0,0,0,40.,32.,18.,4.),T(211.+28.5*math.sin(theta),0.,136.+28.5*math.cos(theta))*Y(deg(theta)))
  print("window",bounds(cross))
  pl=pl.cut(cross)
 emit(k+'Foot',''')
pref=d.parent/'tail17/gen.py'
src=src.replace('dest=Path(__file__).parent.parent/"access17"','dest=d.parent/"access17"')
exec(src,{'__file__':str(pref)})
