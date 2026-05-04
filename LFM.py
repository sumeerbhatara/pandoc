# -*- coding: utf-8 -*-
"""
Created on Sun Apr  5 22:47:40 2020

@author: Steradian
"""

import numpy as np
import matplotlib.pyplot as plt

def LFM(B,T):
    mu = 2*np.pi*B/T
    npoints = np.int(5*B*T + 1)
    delt = np.linspace(-T/2,T/2,npoints)

    Ichannal = np.cos(mu * delt**2 / 2) # Real part 
    Qchannal = np.sin(mu * delt**2 / 2) # Imaginary Part 
    
    LFM = Ichannal + 1j * Qchannal # complex signal 
    
    #Compute the FFT of the LFM waveform 
    LFMFFT = np.fft.fftshift(np.fft.fft(LFM, npoints))
    
    # Plot the real and Inginary parts and the spectrum 
    sampling_interval = T / npoints
    
    freqlimit = 0.5 / sampling_interval
    freq = np.linspace(-freqlimit, freqlimit, npoints)
    
    plt.figure(1)
    plt.plot(delt,Ichannal,'k')
    #axis([-T/2 T/2 -1 1])
    plt.grid(True)
    plt.xlabel('Time - seconds')
    plt.ylabel('Units of Waveform')
    plt.title('Real part of an LFM waveform')
    
    plt.figure(2)
    plt.plot(delt,Qchannal,'k')
    #axis([-T/2 T/2 -1 1])
    plt.grid(True)
    plt.xlabel('Time - seconds')
    plt.ylabel('Units of Waveform')
    plt.title('Imaginary part of LFM waveform')

    plt.figure(3)
    plt.plot(freq, 20*np.log10(np.abs(LFMFFT)),'k')
    #axis tight 
    plt.grid(True)
    plt.xlabel('Frequency - Hz')
    plt.ylabel('Amplitude spectrum')
    plt.title('Spectrum for an LFM waveform')