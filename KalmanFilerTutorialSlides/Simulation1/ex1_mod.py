# -*- coding: utf-8 -*-
"""
Created on Tue Mar 31 17:39:09 2020

@author: Steradian
"""

import numpy as np
from matplotlib import rcParams
rcParams['font.family'] = 'sans-serif'
rcParams['font.sans-serif'] = ['Arial']
import matplotlib.pyplot as plt
from mpl_toolkits import mplot3d

plt.close('all')
dt = 0.1;
u = 2.55;
duration = 10;
CM_IDX = [];
Q = np.array([2, 2, 0, 1, 1, 0]).reshape(-1,1)

Q_estimate = Q #np.zeros((6,1))
Accel_Noise_sigma = 0.1
tkn_x = 10 #measurement noise in x 
tkn_y = 10 #measurement noise in y
tkn_z = 10 #measurement noise in z
tkn_vx = 10 #measurement noise of velocity in x
tkn_vy = 10 #measurement noise of velocity in y
tkn_vz = 10 #Measurement noise of Velocity in Z
measurement_noise_mag = 10;
vel_x_truth = Q[3,0]
vel_y_truth = Q[4,0]
vel_z_truth = Q[5,0]

# Measurement noise covariance
R = np.array([[tkn_x**2, 0,        0,        0,         0,         0        ],
              [0,        tkn_y**2, 0,        0,         0,         0        ], 
              [0,        0,        tkn_z**2, 0,         0,         0        ], 
              [0,        0,        0,        tkn_vx**2, 0,         0        ], 
              [0,        0,        0,        0,         tkn_vy**2, 0        ], 
              [0,        0,        0,        0,         0,         tkn_vz**2]])


# Process Noise Covariance = G.G'sigma^2
# G = [0.5dt^2 0.5dt^2 0 dt dt 0]'
Ex = (Accel_Noise_sigma**2)*np.array([[dt**4/4, dt**4/4, 0,       dt**3/2, dt**3/2, 0    ], 
                                      [dt**4/4, dt**4/4, 0,       dt**3/2, dt**3/2, 0    ], 
                                      [0,       0,       0,       0,       0,       0    ], 
                                      [dt**3/2, dt**3/2, 0,       dt**2,   dt**2,   0    ], 
                                      [dt**3/2, dt**3/2, 0,       dt**2,   dt**2,   0    ], 
                                      [0,       0,       0,       0,       0,       0    ]])
P = Ex;

# State transition matrix
A = np.array([[1, 0, 0, dt, 0,  0 ], 
              [0, 1, 0, 0,  dt, 0 ],
              [0, 0, 1, 0,  0,  dt],
              [0, 0, 0, 1,  0,  0 ],
              [0, 0, 0, 0,  1,  0 ],
              [0, 0, 0, 0,  0,  1 ]])
              
# Control matrix
B = np.array([dt**2/2, dt**2/2, 0, dt, dt, 0]).reshape(-1,1)

# Measurement matrix
H = np.array([[1, 0, 0, 0, 0, 0],
              [0, 1, 0, 0, 0, 0],
              [0, 0, 1, 0, 0, 0],
              [0, 0, 0, 1, 0, 0],
              [0, 0, 0, 0, 1, 0],
              [0, 0, 0, 0, 0, 1]])
              
#Initial variables
Q_Loc = np.empty((3,0))
Q_Loc_x = np.empty((0,1))
Q_Loc_y = np.empty((0,1))
Q_Loc_z = np.empty((0,1))
Vel_measured = np.empty((0,1))
Q_Measure = np.empty((6,0))
Q_Loc_MeasureX = np.empty((0,1))
Q_Loc_MeasureY = np.empty((0,1))
Q_Loc_MeasureZ = np.empty((0,1))

#fig = plt.figure(1)
#plt.clf()
#ax = fig.add_subplot(111, projection='3d')
for t in np.arange(0, duration, dt):
    targetAccel_noise = Accel_Noise_sigma*np.array([(dt**2/2)*np.random.normal(), (dt**2/2)*np.random.normal(), 0, dt*np.random.normal(), dt*np.random.normal(), 0]).reshape(-1,1)
    Q = np.dot(A, Q) + B*u + targetAccel_noise
    measurement_noise = measurement_noise_mag*np.random.normal()
    Measurement = np.dot(H, Q) + measurement_noise;
    Q_Loc = np.hstack((Q_Loc, Q[0:3]))
    Q_Loc_x = np.vstack((Q_Loc_x, Q[0:1]))
    Q_Loc_y = np.vstack((Q_Loc_y, Q[1:2]))
    Q_Loc_z = np.vstack((Q_Loc_z, Q[2:3]))
    Q_Measure = np.hstack((Q_Measure, Measurement))
    Q_Loc_MeasureX = np.vstack((Q_Loc_MeasureX, Measurement[0:1]))
    Q_Loc_MeasureY = np.vstack((Q_Loc_MeasureY, Measurement[1:2]))
    Q_Loc_MeasureZ = np.vstack((Q_Loc_MeasureZ, Measurement[2:3]))
    Vel_measured   = np.vstack((Vel_measured,   Measurement[3:6]))
    

#ax.scatter3D(Q_Loc_MeasureX.squeeze(), Q_Loc_MeasureY.squeeze(), Q_Loc_MeasureZ.squeeze(), c='b', marker='o')
#ax.scatter3D(Q_Loc_x.squeeze(), Q_Loc_y.squeeze(), Q_Loc_z.squeeze(), c = 'g', marker='*')
#plt.grid(True)

#Estimated variables
Q_Loc_estimate = np.empty((0,1))
Q_Loc_estimateX = np.empty((0,1))
Q_Loc_estimateY = np.empty((0,1))
Q_Loc_estimateZ = np.empty((0,1))
Vel_estimate = np.empty((0,1))
Q = np.array([0, 0, 0, 0, 0, 0]).reshape(-1,1)
P_estimate = P
Predic_state = np.empty((0,1))
Predic_var = np.empty((0,1))

for t in range(Q_Loc.shape[1]):
    Q_estimate = np.dot(A, Q_estimate)+ B*u
    Predic_state = Q_estimate
    P = np.matmul(np.matmul(A, P), A.T) + Ex
    Predic_var = P
    K = np.matmul(np.dot(P, H.T), np.linalg.pinv(np.matmul(np.matmul(H, P), H.T) + R))
    if np.isnan(any(Q_Measure[:,t])) == 0:
        Q_estimate = Q_estimate + np.matmul(K, (Q_Measure[:,t].reshape(-1,1) - np.matmul(H, Q_estimate)))
    P = np.matmul((np.eye(6) - np.matmul(K,H)), P)
    Q_Loc_estimate  = np.vstack((Q_Loc_estimate, Q_estimate[0:3]))
    Q_Loc_estimateX = np.vstack((Q_Loc_estimateX, Q_estimate[0:1]))
    Q_Loc_estimateY = np.vstack((Q_Loc_estimateY, Q_estimate[1:2]))
    Q_Loc_estimateZ = np.vstack((Q_Loc_estimateZ, Q_estimate[2:3]))
    Vel_estimate    = np.vstack((Vel_estimate, Q_estimate[3:6]))

fig = plt.figure(2)
plt.clf()
tt = np.arange(0, duration, dt)
Vel_x = vel_x_truth + tt*u
Vel_y = vel_y_truth + tt*u
Vel_z = vel_z_truth + tt*0

plt.subplot(321)
plt.title('Position measurement vs estimation')
plt.plot(tt, Q_Loc_x,'-r.')
plt.plot(tt, Q_Loc_MeasureX,'-k.')
plt.plot(tt, Q_Loc_estimateX,'-g.')
plt.xlabel('t')
plt.ylabel('Meters')
plt.legend(['Truth (x)', 'Measurement (x)', 'Estimate (x)'])
plt.grid(True)

plt.subplot(323)
plt.plot(tt, Q_Loc_y,'-r.')
plt.plot(tt, Q_Loc_MeasureY,'-k.')
plt.plot(tt, Q_Loc_estimateY,'-g.')
plt.xlabel('t')
plt.ylabel('Meters')
plt.legend(['Truth (y)', 'Measurement (y)', 'Estimate (y)'])
plt.grid(True)

plt.subplot(325)
plt.plot(tt, Q_Loc_z,'-r.')
plt.plot(tt, Q_Loc_MeasureZ,'-k.')
plt.plot(tt, Q_Loc_estimateZ,'-g.')
plt.xlabel('t')
plt.ylabel('Meters')
plt.legend(['Truth (z)', 'Measurement (z)', 'Estimate (z)'])
plt.grid(True)

plt.subplot(322)
plt.title('Velocity measurement vs estimation')
plt.plot(tt, Vel_x,'-r.')
plt.plot(tt, Vel_measured[0::3],'-k.')
plt.plot(tt, Vel_estimate[0::3],'-g.')
plt.xlabel('t')
plt.ylabel('m/s')
plt.legend(['Truth (z)', 'Measurement (x)', 'Estimate (x)'])
plt.grid(True)

plt.subplot(324)
plt.plot(tt, Vel_y,'-r.')
plt.plot(tt, Vel_measured[1::3],'-k.')
plt.plot(tt, Vel_estimate[1::3],'-g.')
plt.xlabel('t')
plt.ylabel('m/s')
plt.legend(['Truth (z)', 'Measurement (y)', 'Estimate (y)'])
plt.grid(True)

plt.subplot(326)
plt.plot(tt, Vel_z,'-r.')
plt.plot(tt, Vel_measured[2::3],'-k.')
plt.plot(tt, Vel_estimate[2::3],'-g.')
plt.xlabel('t')
plt.ylabel('m/s')
plt.legend(['Truth (z)', 'Measurement (z)', 'Estimate (z)'])
plt.grid(True)

fig = plt.figure(3)
plt.clf()
ax = fig.add_subplot(111, projection='3d')
ax.scatter3D(Q_Loc_x.squeeze(),Q_Loc_y.squeeze(),Q_Loc_z.squeeze(), c = 'g', marker='+');
ax.scatter3D(Q_Loc_MeasureX.squeeze(),Q_Loc_MeasureY.squeeze(),Q_Loc_MeasureZ.squeeze(), c='b', marker='.');
ax.scatter3D(Q_Loc_estimateX.squeeze(),Q_Loc_estimateY.squeeze(),Q_Loc_estimateZ.squeeze(), c ='r', marker='o');
ax.legend(['Truth','Measured location','Estimated location']);
