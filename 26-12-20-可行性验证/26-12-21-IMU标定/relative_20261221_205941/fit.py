from pathlib import Path
import numpy as np
p=Path(__file__).parent
a=np.loadtxt(p/'points.csv',skiprows=1,delimiter=',')
x,z=a[:,5],a[:,7]
def estimate(mask):
 b,c,d=np.linalg.lstsq(np.c_[2*x,2*z,np.ones(len(x))][mask],(x*x+z*z)[mask],rcond=None)[0]
 g=np.degrees(np.arctan2(b-x,z-c))
 return g-g[0],b,c
motor=a[:,1]-a[0,1]
imu=a[:,4]-a[0,4]
g,b,c=estimate(slice(None))
test=estimate(slice(3,22))[0]
print(b,c,'return MAE',np.mean(abs(test[22:40]-motor[22:40])),np.mean(abs(imu[22:40]-motor[22:40])))
np.savetxt(p/'gravity_fit.csv',np.c_[a[:,0],motor,imu,g,imu-motor,g-motor,test],delimiter=',',fmt='%.6f',header='target,motor_change,imu_change,gravity_fit_change,imu_minus_motor,fit_minus_motor,outbound_fit_change',comments='')
