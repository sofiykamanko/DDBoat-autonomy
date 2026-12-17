from mycontractor import *
from roblib import *


def cdist(d,ax,ay,bx,by):
	d2=sqr(d)
	vx=ax-bx
	vy=ay-by
	vx2=sqr(vx)
	vy2=sqr(vy)
	d2=d2&(vx2+vy2)
	d2,d=csqr(d2,d)
	d2,vx2,vy2=cadd(d2,vx2,vy2)
	vx2,vx=csqr(vx2,vx)
	vy2,vy=csqr(vy2,vy)
	vx,ax,bx=cminus(vx,ax,bx)
	vy,ay,by=cminus(vy,ay,by)
	return d,ax,ay,bx,by


_x,_y=[66,-44,-9,-30,12,-20,0,-50],[-70,55,30,-15,70,0,10,-50]
N=len(_x)
_d=[[0. for i in range(N)] for j in range(N)]
D=[[Interval(-oo,oo) for i in range(N)] for j in range(N)]
X=[Interval(-oo,oo) for i in range(N)]
Y=[Interval(-oo,oo) for i in range(N)]
for i in range(0,N):
	for j in range(0,N):
		if i!=j:
			_d[i][j]=int(round(sqrt((_x[j]-_x[i])**2+(_y[j]-_y[i])**2)))
			D[i][j]=Interval(_d[i][j]-0.5,_d[i][j]+0.5)
		else: D[i][j]=Interval(0,0)


ax=init_figure(-100,100,-100,100)


for i in range(0,3):
	X[i]=Interval(_x[i]-3,_x[i]+3)
	Y[i]=Interval(_y[i]-3,_y[i]+3)
	draw_box_border(X[i].lb,X[i].ub,Y[i].lb,Y[i].ub,'blue',1)


for k in range(0,10):  
	for i in range(0,N):
		for j in range(0,N):
			if i!=j:
				D[i][j],X[i],Y[i],X[j],Y[j]=cdist(D[i][j],X[i],Y[i],X[j],Y[j])
				draw_box_border(X[i].lb,X[i].ub,Y[i].lb,Y[i].ub,'lightgray',1)


for i in range(0,N):  
	draw_box_border(X[i].lb,X[i].ub,Y[i].lb,Y[i].ub,'green',2)

for i in range(0,N):
	draw_box_border(_x[i]-0.2,_x[i]+0.2,_y[i]-0.2,_y[i]+0.2,'red',2)


pause(60)