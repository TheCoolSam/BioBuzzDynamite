from verify3 import *
C,F,M,tools=update()
for n,v in {**C,**M}.items():
 if n.startswith(('L','R','W','F','P','S','B','I','M','G')):print(n, np.round(v['B'][0],2),np.round(v['B'][1],2))
