from seat05 import *
def direct(s,tag):
 a={};r=35.56
 for y in [0.,1.,-1.]:
  z=low(0.,y,r)
  c=b.Vertex(0.,y,z)
  g,i,j=s.distance_to_with_closest_points(c)
  h=common(s,b.Pos(0.,y,z)*b.Sphere(r))
  a[str(y)]=dict(gap=g-r,near=[i.X,i.Y,i.Z],common=h)
  print(tag,y,a[str(y)],flush=True)
 return a
if __name__=='__main__':report(HERE/'evidence/profile05.json',direct(fork05(),'I05'))

