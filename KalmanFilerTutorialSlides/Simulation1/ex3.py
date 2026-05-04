# -*- coding: utf-8 -*-
"""
Created on Thu Apr  2 16:25:31 2020

@author: Steradian
"""
import numpy as np

#Read radar data

dt = 0.1
accel_sigma_x = 5
accel_sigma_y = 12
num_states = 4   #[x, y, vx, vy].T
num_measurements = 3 #[r, rd, theta]
currState_rrd = np.zeros((3,1))
total_duration = 10
KF_initialized = False
x_est = np.ones((num_states, 1))

# Constant velocity model
A = np.array([[1, 0, dt,  0],
              [0, 1,  0, dt],
              [0, 0,  1,  0],
              [0, 0,  0,  1]])

B = np.array([accel_sigma_x*dt**2/2, accel_sigma_y*dt**2/2, accel_sigma_x*dt, accel_sigma_y*dt]).reshape(-1, 1)

# Process noise covariance
Q = np.matmul(B, B.T)

H = np.zeros((num_measurements, num_states))

# Measurement noise covariance
R = 10*np.eye(num_measurements)

# Estimation error covariance
P = np.diag([1000.0, 1000.0, 1000.0, 1000.0])

initPosition = np.array([10, 20])
movementRadius = 15
velocity = 5
currPosition = initPosition

def gen_radar_data():
    
    ang   = np.arange(0, total_duration, dt)
    x     = movementRadius*np.cos(ang) + initPosition[0]
    y     = movementRadius*np.sin(ang) + initPosition[1]
    r     = np.sqrt(x**2 + y**2)
    rd    = np.diff(r)/dt
    rd    = np.append([0], rd)
    sinAz = np.sin(np.arctan(np.divide(y,x)))
    
    return np.vstack((r, rd, sinAz))

def compute_Hmat(state_xyz, state_rrd):
    
    x, y, vx, vy = state_xyz.squeeze()
    r, rd, sinAz = state_rrd.squeeze()
    
    H[0,0] = sinAz
    H[0,1] = y/r
    H[0,2] = 0
    H[0,3] = 0
    
    H[1,0] = vx/r - sinAz*rd/r
    H[1,1] = vy/r - y*rd/(r**2)
    H[1,2] = sinAz
    H[1,3] = y/r
    
    H[2,0] = 1/r - (sinAz**2)/r
    H[2,1] = -y*sinAz/(r**2)
    H[2,2] = 0
    H[2,3] = 0

if __name__ == '__main__':
    count = 0
    
    measurements = gen_radar_data()

    r, rd, sinAz = measurements[:,0].squeeze()
    
    x_est[0] = r*sinAz
    x_est[1] = np.sqrt(r**2 - x_est[0]**2)
    x_est[2] = 0
    x_est[3] = rd
    
    currState_xyz = np.zeros((4, 100))
    for tt in np.arange(0, total_duration, dt):
    
        if (count == 0):
            currState_xyz[:,count] = np.matmul(A, x_est).squeeze()
        else:
            currState_xyz[:,count] = np.matmul(A, currState_xyz[:,count - 1]).squeeze()
    
        # P = APA' + Q
        P = np.matmul(A, np.matmul(P, A.T)) + Q
    
        # Compute predicted measurements
        # x_k+1 = H(x_k)
        # Compure range, rangeRate and azimuth angle
        r = np.sqrt(currState_xyz[0, count]**2 + currState_xyz[1, count]**2)
        
        rrd = np.zeros((3,1))
        rrd[0] = r
        rrd[1] = (currState_xyz[0,count]*currState_xyz[3,count] + currState_xyz[1,count]*currState_xyz[3,count])/r
        rrd[2] = currState_xyz[0,count]/r
        
        currState_rrd = np.hstack((currState_rrd, rrd))
        
        compute_Hmat(currState_xyz[:,count], rrd)
        
        #compute residual
        res = measurements[:,count].reshape(-1,1) - rrd
        
        #Variance of residual S = (HPH' + R)
        S = np.matmul(H, np.matmul(P, H.T)) + R
        
        invS = np.linalg.pinv(S)
        
        #Kalman Gain = PH'(invS)
        K = np.matmul(np.matmul(P, H.T), invS)
        
        rrdP = currState_xyz[:,count].reshape(-1,1) + np.matmul(K, res)
        currState_xyz[:,count] = rrdP.squeeze()
        
        P = np.matmul((np.eye(num_states) - np.matmul(K, H)), P)
        
        count = count + 1

def kalmanFilter_updateQ():
    pass

def kalmanFilter_updateF():
    y = z - Hx
    PHt = KF_P * H.T
    S = H * PHt + R    
    K = PHt * (S.I)
    
    KF_x = KF_x + K * y
    KF_P = (KF_I - K * H) * KF_P

def kalmanFilter_predict():
    KF_x = KF_F * KF_x
    KF_P = KF_F * KF_P * KF_F.T + KF_Q

def kalmanFilter_getx():
    return KF_x

def calculate_jacobian(px, py, vx, vy, THRESH = 0.0001, ZERO_REPLACEMENT = 0.0001):
    d_squared = px * px + py * py 
    d = np.sqrt(d_squared)
    d_cubed = d_squared * d
  
    if d_squared < THRESH:
 
        print("WARNING: in calculate_jacobian(): d_squared < THRESH")
        H = np.matrix(np.zeros([3, 4]))
 
    else:

        r11 = px / d
        r12 = py / d
        r21 = -py / d_squared
        r22 = px / d_squared
        r31 = py * (vx * py - vy * px) / d_cubed
        r32 = px * (vy * px - vx * py) / d_cubed
  
        H = np.matrix([[r11, r12, 0, 0], 
                       [r21, r22, 0, 0], 
                       [r31, r32, r11, r12]])

    return H

def cartesian_to_polar(x, y, vx, vy, THRESH = 0.0001):
    """   
    Converts 2d cartesian position and velocity coordinates to polar coordinates

    Args:
      x, y, vx, vy : floats - position and velocity components in cartesian respectively 
      THRESH : float - minimum value of rho to return non-zero values
  
    Returns: 
      rho, drho : floats - radius and velocity magnitude respectively
      phi : float - angle in radians
    """  

    rho = np.sqrt(x * x + y * y)
    phi = np.arctan2(y, x)
  
    if rho < THRESH:
        print("WARNING: in cartesian_to_polar(): d_squared < THRESH")
        rho, phi, drho = 0, 0, 0
    else:
        drho = (x * vx + y * vy) / rho
    
    return rho, phi, drho

def kalmanFilter_update(z, H, Hx, R):

    y = z - Hx
    PHt = KF_P * H.T
    S = H * PHt + R    
    K = PHt * (S.I)
    
    KF_x = KF_x + K * y
    KF_P = (KF_I - K * H) * KF_P
    
def EKF_update():
    kalmanFilter_updateF(dt)
    kalmanFilter_updateQ(dt)
    kalmanFilter_predict()
    
    z = np.matrix(data_get_raw()).T
    x = kalmanFilter_getx()
    
    px, py, vx, vy = x[0, 0], x[1, 0], x[2, 0], x[3, 0]
    rho, phi, drho = cartesian_to_polar(px, py, vx, vy)
    H = calculate_jacobian(px, py, vx, vy)
    Hx = (np.matrix([[rho, phi, drho]])).T
    R = KF_R 
         
    kalmanFilter_update(z, H, Hx, R)

def EKF_process():
    if KF_initialized:
        EKF_update()
    else:
        EKF_start()
      


    