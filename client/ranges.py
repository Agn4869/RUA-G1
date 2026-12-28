import math
BOUNDS=[(-3.0892, 2.6704), (-1.5882, 2.2515), (-2.618, 2.618), (-1.0472, 2.0944), (-1.97222, 1.97222), (-1.61443, 1.61443), (-1.61443, 1.61443), (-3.0892, 2.6704), (-2.2515, 1.5882), (-2.618, 2.618), (-1.0472, 2.0944), (-1.97222, 1.97222), (-1.61443, 1.61443), (-1.61443, 1.61443)]
def limits(i,q):
    a,b=BOUNDS[i]
    return math.ceil(math.degrees(a-q)*10)/10,math.floor(math.degrees(b-q)*10)/10
def allowed(q,d):
    return len(q)==len(d)==14 and any(d) and all(math.isfinite(x) and lo<=v+math.radians(x)<=hi for (lo,hi),v,x in zip(BOUNDS,q,d))
