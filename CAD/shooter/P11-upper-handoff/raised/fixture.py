"""Numerical helpers for the local documented hardware fixture bank."""
import argparse,sys
from pathlib import Path
from rig import *
D=Path(__file__).resolve().parent
def shape(s):
    V,f,_=mesh(s,.18,.4)
    m=fcl.BVHModel();m.beginModel(len(f),len(V));m.addSubModel(V.astype(float),f);m.endModel()
    return m,V
def overlap(a,b):
    c=a.intersect(b)
    return (sum(s.volume for s in c.solids()),c) if c is not None else (0,None)
