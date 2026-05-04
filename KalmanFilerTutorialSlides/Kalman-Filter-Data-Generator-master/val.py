from matplotlib import rcParams
rcParams['font.family'] = 'sans-serif'
rcParams['font.sans-serif'] = ['Arial']
import matplotlib.pyplot as plt
import numpy as np
from tools import polar_to_cartesian

plt.style.use('ggplot')

file = "f100-sensor_measurements.txt"

with open(file,'r') as f :
    f = f.readlines()
    num_lines = sum(1 for line in f)
#    GT = np.zeros((int(num_lines/2),2))
#    L  = np.zeros((int(num_lines/2),2))
#    R  = np.zeros((int(num_lines/2),3))
    
    GT = np.zeros((0,4))
    L  = np.zeros((0,2))
    R  = np.zeros((0,3))
    
    i  = 0
    j  = 0
    for line in f :
        line = line.split('\t')
        if (line[0]=='L'):
            try :
                #L[i][0] = line[1]
                #L[i][1] = line[2]
                #GT[i][0] = line[4]
                #GT[i][1] = line[5]
                
                L = np.vstack((L, [float(line[1]), float(line[2])]))
                GT = np.vstack((GT, [float(line[4]), float(line[5]), float(line[6]), float(line[7])]))
                i+=1
            except Exception as e:
                pass
        else :
            try :
                x,y,vx,vy = polar_to_cartesian(float(line[1]), float(line[2]), float(line[3]))
                R = np.vstack((R, [float(line[1]), float(line[2]), float(line[3])]))
#                R[j][0] = x
#                R[j][1] = y
                print(x, y)
#                GT[j][0] = line[5]
#                GT[j][1] = line[6]
                GT = np.vstack((GT, [float(line[5]), float(line[6]), float(line[7]), float(line[8])]))
                j+=1
            except Exception as e:
                pass

#print(L)
plt.figure(1); plt.clf()
GTT = GT.T
LT = L.T
RT = R.T
plt.plot(np.sqrt(GTT[0,:]**2 + GTT[1,:]**2), color='tab:orange', marker='<')
#plt.plot(np.sqrt(LT[0,:]**2 + LT[1,:]**2),'.-r')
plt.plot(RT[0,:],color='tab:purple', marker='o')
plt.legend(['ground truth', 'radar measurement'])
plt.xlabel('Time step')
plt.ylabel('Range in m')
plt.grid(True)
plt.show()
