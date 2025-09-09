import numpy as np
import matplotlib.pyplot as plt
from pyquaternion import Quaternion
# import quaternion


#plt.rcParams['figure.facecolor']='gray'
#plt.rcParams['axes.facecolor']='gray'

fd = open('View_smooth_rpy.txt')


L_rpy = []
for le in fd.readlines():
    x,y,z,sx,sy,sz = le.split(',')
    
    x = float(x)
    y = float(y)
    z = float(z)
    sx = float(sx)
    sy = float(sy)
    sz = float(sz)
    L_rpy.append([x,y,z,sx,sy,sz])
    
L_rpy = np.array(L_rpy)

# 绘图

plt.plot(L_rpy[:,:3],'--')
plt.plot(L_rpy[:,3:])


plt.show()

