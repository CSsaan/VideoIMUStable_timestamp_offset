import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

fd_accl = open(r'D:\Users\Desktop\video_IMU\outdoor\parallel\2025-04-19-11-30-02_acc(2).txt','r')


fd = open(r'D:\Users\Desktop\video_IMU\outdoor\parallel\2025-04-19-11-30-02_motion(2).txt','r')
L_gyro = []
tm_LAST = None
L_tm_diff = []
tm_LL = None
for le,la in zip(fd.readlines(),fd_accl.readlines()):
    parts = le.split(' ') # -0.039163 0.065813 0.025933 1739169305143
    x,y,z,tm = parts
    x = float(x)
    y = float(y)
    z = float(z)
    tm = float(tm)
    
    parts2 = la.split(' ') # -0.039163 0.065813 0.025933 1739169305143
    x2,y2,z2,tm2 = parts2
    x2 = float(x2) * 0
    y2 = float(y2) * 0
    z2 = float(z2) * 0  #这个采集的数据accl数据全相同，是有误的
    tm2 = float(tm2)
    
    assert(tm==tm2)
    
    if tm_LAST is None:
       mili_seconds = 0
       tm_LAST = tm
    else:
       mili_seconds = (tm - tm_LAST) * 1e-3
    
    if tm_LL is None:
       L_tm_diff.append(0)
    else:
       L_tm_diff.append((tm - tm_LL))
    
    tm_LL = tm
    
    L_gyro.append([tm*1e6,mili_seconds,z,y,x,z2,y2,x2])

L_gyro = np.array(L_gyro)

L_tm_diff = np.array(L_tm_diff)

#plt.plot(L_tm_diff)
#plt.show()


# 转csv
columns = ['time','seconds_elapsed','z','y','x','az','ay','ax']

df = pd.DataFrame(L_gyro,columns=columns)

df.to_csv(r'D:\Users\Desktop\video_IMU\outdoor\parallel\Gyroscope.csv',index=False)
