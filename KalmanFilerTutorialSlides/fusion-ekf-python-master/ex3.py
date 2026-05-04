# -*- coding: utf-8 -*-
"""
Created on Thu Apr  2 14:28:45 2020

@author: Steradian
"""

from ex3_kalmanfilter import KalmanFilter
from datapoint import DataPoint
from ex3_ekf import EKF
from ex3_tools import get_RMSE
import numpy as np
from matplotlib import rcParams
rcParams['font.family'] = 'sans-serif'
rcParams['font.sans-serif'] = ['Arial']
import matplotlib.pyplot as plt

plt.style.use('ggplot')

radar_raw = np.zeros((0, 3))
state_est = np.zeros((0, 4))
ground_truth = np.zeros((0, 4))

def parse_data(file_path):
  """
    Args:
    file_path 
      - path to a text file with all data. 
      - each line should have the following format:
          [SENSOR ID] [SENSOR RAW VALUES] [TIMESTAMP] [GROUND TRUTH VALUES]

          Example 1: 
          line with three measurements from a radar sensor in polar coordinate 
          followed by a timestamp in unix time 
          followed by the the "ground truth" which is
          actual real position and velocity in cartesian coordinates (four state variables)

          R 8.46642 0.0287602 -3.04035  1477010443399637  8.6 0.25  -3.00029  0
          (R) (rho) (phi) (drho) (timestamp) (real x) (real y) (real vx) (real vy)

          Example 2:
          line with two measurements from a lidar sensor in cartesian coordinates 
          followed by a timestamp in unix time
          followed by the the "ground truth" which is 
          the actual real position and velocity in cartesian coordinates (four state variables)

          L 8.44818 0.251553  1477010443449633  8.45  0.25  -3.00027  0

    Returns:
      all_sensor_data, all_ground_truths
      - two lists of DataPoint() instances 

  """

  all_sensor_data = []
  all_ground_truths = []  

  with open(file_path) as f:
      
    for line in f:
      data = line.split() 
      
      if data[0]  == 'L':
        
        sensor_data = DataPoint({ 
          'timestamp': int(data[3]),
          'name': 'lidar',
          'x': float(data[1]), 
          'y': float(data[2])
        })
        
        g = {'timestamp': int(data[3]),
             'name': 'state',
             'x': float(data[4]),
             'y': float(data[5]),
             'vx': float(data[6]),
             'vy': float(data[7])
        }
          
        ground_truth = DataPoint(g)
                
      elif data[0] == 'R':
          
        sensor_data = DataPoint({ 
          'timestamp': int(data[4]),
          'name': 'radar',
          'rho': float(data[1]), 
          'phi': float(data[2]),
          'drho': float(data[3])
        })
       
        g = {'timestamp': int(data[4]),
             'name': 'state',
             'x': float(data[5]),
             'y': float(data[6]),
             'vx': float(data[7]),
             'vy': float(data[8])
        }
        ground_truth = DataPoint(g)  

      all_sensor_data.append(sensor_data)
      all_ground_truths.append(ground_truth)

  return all_sensor_data, all_ground_truths

def get_state_estimations(EKF, all_sensor_data):
  """
  Calculates all state estimations given a FusionEKF instance() and sensor measurements

  Args:
    EKF - an instance of a FusionEKF() class 
    all_sensor_data - a list of sensor measurements as a DataPoint() instance

  Returns:
    all_state_estimations 
      - a list of all state estimations as predicted by the EKF instance
      - each state estimation is wrapped in  DataPoint() instance
  """

  all_state_estimations = []

  for data in all_sensor_data:
    
    EKF.process(data)
  
    x = EKF.get()
    px, py, vx, vy = x[0, 0], x[1, 0], x[2, 0], x[3, 0]

    g = {'timestamp': data.get_timestamp(),
         'name': 'state',
         'x': px,
         'y': py,
         'vx': vx,
         'vy': vy }

    state_estimation = DataPoint(g)  
    all_state_estimations.append(state_estimation)
    
  return all_state_estimations 

def print_EKF_data(all_sensor_data, all_ground_truths, all_state_estimations, RMSE):
  """
  Prints all relevant EKF data in a nice formal

  Args:
    all_sensor_data
      - a list of sensor measurements as DataPoint() instances
    all_state_estimations
      - a list of state estimations as DataPoint() instances
    all_ground_truths
      - a list of ground truths as DataPoint instances
    RMSE
      - a list of the four computed root-mean-square error of the four state variables considered

    Returns: None 
  """

  px, py, vx, vy = RMSE
  global radar_raw, state_est, ground_truth

  print("-----------------------------------------------------------")
  print('{:10s} | {:>7s}  | {:>7s}  | {:>7s}  | {:>7s}  |'.format("", "x", "y", "vx", "vy"))
  print('{:10s} | {:8.3f} | {:8.3f} | {:8.3f} | {:8.3f} |'.format("RMSE:", px, py, vx, vy))
  #print("-----------------------------------------------------------")
  #print("NUMBER OF DATA POINTS:", len(all_sensor_data))
  #print("-----------------------------------------------------------")  

  i = 1
  for s, p, t in zip(all_sensor_data, all_state_estimations, all_ground_truths):
      
    #print("-----------------------------------------------------------")
    #print("#", i, ":", s.get_timestamp())
    #print("-----------------------------------------------------------")  

    if s.get_name() == 'lidar':
      x, y = s.get_raw()
      #print('{:15s} | {:8.3f} | {:8.3f} |'.format("LIDAR:", x, y))
    else:
      rho, phi, drho = s.get_raw()
      #print('{:15s} | {:8.3f} | {:8.3f} | {:8.3f} |'.format("RADAR:", rho, phi, drho))
      radar_raw = np.vstack((radar_raw, [rho, phi, drho]))

    x, y, vx, vy = p.get()
    #print('{:15s} | {:8.3f} | {:8.3f} | {:8.3f} | {:8.3f} |'.format("PREDICTION:", x, y, vx, vy))
    state_est = np.vstack((state_est, [x, y, vx, vy]))

    x, y, vx, vy = t.get()
    #print('{:15s} | {:8.3f} | {:8.3f} | {:8.3f} | {:8.3f} |'.format("TRUTH:", x, y, vx, vy))
    ground_truth = np.vstack((ground_truth, [x, y, vx, vy]))

    i += 1

lidar_R = np.matrix([[0.01, 0], 
                     [0, 0.01]])

radar_R = np.matrix([[0.09, 0, 0], 
                     [0, 0.000009, 0], 
                     [0, 0, 0.09]])

lidar_H = np.matrix([[1, 0, 0, 0],
                     [0, 1, 0, 0]])

P = np.matrix([[1000, 0, 0, 0],
               [0, 1000, 0, 0],
               [0, 0, 1000, 0], 
               [0, 0, 0, 1000]])

Q = np.matrix(np.zeros([4, 4]))
F = np.matrix(np.eye(4))

d = {
  'number_of_states': 4, 
  'initial_process_matrix': P,
  'radar_covariance_matrix': radar_R,
  'lidar_covariance_matrix': lidar_R, 
  'lidar_transition_matrix': lidar_H,
  'inital_state_transition_matrix': F,
  'initial_noise_matrix': Q, 
  'acceleration_noise_x': 9,
  'acceleration_noise_y': 9
}

EKF1 = EKF(d)
 
all_sensor_data, all_ground_truths = parse_data("data/f100-sensor_measurements.txt")
all_state_estimations = get_state_estimations(EKF1, all_sensor_data)
px, py, vx, vy = get_RMSE(all_state_estimations, all_ground_truths)

print_EKF_data(all_sensor_data, all_ground_truths, all_state_estimations, 
               RMSE = [px, py, vx, vy])

plt.figure(1); plt.clf()
plt.plot(ground_truth[:,0], ground_truth[:,1], color='tab:orange', marker='.')
plt.plot(state_est[:,0], state_est[:,1], color='tab:purple', marker='.')
plt.grid(True)
plt.legend(['ground truth', 'estimated position'])
plt.xlabel('$x$ position in m')
plt.ylabel('$y$ position in m')

plt.figure(2); plt.clf()
plt.plot(state_est[:,0] - ground_truth[:,0], color='tab:orange', marker='.')
plt.plot(state_est[:,1] - ground_truth[:,1], color='tab:purple', marker='.')
plt.grid(True)
plt.legend(['Error in $x$ position', 'Error in $y$ position'])
plt.xlabel('Time step')
plt.ylabel('m')

plt.figure(3); plt.clf()
plt.plot(state_est[:,2] - ground_truth[:,2], color='tab:orange', marker='.')
plt.plot(state_est[:,3] - ground_truth[:,3], color='tab:purple', marker='.')
plt.grid(True)
plt.legend(['Error in $v_x$', 'Error in $v_y$'])
plt.xlabel('Time step')
plt.ylabel('m/s')


