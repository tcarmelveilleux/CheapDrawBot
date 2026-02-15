# -*- coding: utf-8 -*-
"""
Created on Sun Apr 05 16:25:54 2015

@author: veilleux
"""

from scipy.optimize import fsolve
import math
import timeit
from pylab import *

class SolverTheta:
    def __init__(self, initial_theta1, initial_theta2):
        self.bx = 0.0
        self.by = 0.0
        self.initial_theta1 = initial_theta1
        self.initial_theta2 = initial_theta2
        self.lll = 128.0 / 2.0
        self.kkk = 95.0

    
    def __call__(self, params):
        theta1, theta2 = params
        self.funcount += 1        
        
        f1 = math.sqrt((self.bx + self.lll - 40.0*math.cos(theta2))**2.0 + (self.by-40*math.sin(theta2))**2.0) - self.kkk
        f2 = math.sqrt((self.bx - self.lll - 40.0*math.cos(theta1))**2.0 + (self.by-40*math.sin(theta1))**2.0) - self.kkk

        return (f1, f2)

    def solve(self, bx, by):
        self.bx = bx
        self.by = by
        self.funcount = 0
        
        return fsolve(self, (self.initial_theta1, self.initial_theta2))

class SolverXY:
    def __init__(self, initial_bx, initial_by):
        self.theta1 = math.pi / 2.0
        self.theta2 = math.pi / 2.0
        self.initial_bx = initial_bx
        self.initial_by = initial_by

    def __call__(self, params):
        bx, by = params
        self.funcount += 1        
        
        f1 = math.sqrt((bx + 50.0 - 40.0*math.cos(self.theta2))**2.0 + (by-40*math.sin(self.theta2))**2.0) - 95.0
        f2 = math.sqrt((bx - 50.0 - 40.0*math.cos(self.theta1))**2.0 + (by-40*math.sin(self.theta1))**2.0) - 95.0    

        return (f1, f2)

    def solve(self, theta1, theta2):
        self.theta1 = theta1
        self.theta2 = theta2
        self.funcount = 0
        
        return fsolve(self, (self.initial_bx, self.initial_by))

def draw_robot(ax, OD, OE, r1, r2, theta1, theta2, bx, by):
    DA = (r2 * math.cos(theta2), r2 * math.sin(theta2))
    EC = (r1 * math.cos(theta1), r1 * math.sin(theta1))
    
    circle_OD = plt.Circle(OD, r2, color='b')
    circle_OE = plt.Circle(OE, r1, color='b')
    
    OA = (OD[0] + DA[0], OD[1] + DA[1])
    OC = (OE[0] + EC[0], OE[1] + EC[1])
        
    line_AB = plt.Line2D((OA[0], bx), (OA[1], by), color='k', marker = '.')
    line_CB = plt.Line2D((OC[0], bx), (OC[1], by), color='k', marker = '.')
    
    
    ax.add_artist(circle_OD)
    ax.add_artist(circle_OE)
    ax.add_artist(line_AB)
    ax.add_artist(line_CB)
        
if __name__ == "__main__":
    solver_theta = SolverTheta(math.pi/2.0, math.pi/2.0)
    theta1, theta2 = solver_theta.solve(0.0, 70.0)

    solver_xy = SolverXY(0.0, 80.0)
    bx, by =  solver_xy.solve(theta1, theta2)

    print (theta1, theta2)
    print solver_theta((theta1, theta2))
    print solver_theta.funcount

    print (bx, by)
    print solver_xy((bx, by))
    print solver_xy.funcount

    theta1_list = linspace(0.001, math.pi-0.001, 100)
    theta2_list = linspace(0.001, math.pi-0.001, 100)

    bxs = []
    bys = []

    for theta1 in theta1_list:
        for theta2 in theta2_list:
            bx, by = solver_xy.solve(theta1, theta2)
            bxs.append(bx)
            bys.append(by)

    figure()
    ax = gca()
    
    plot(bxs, bys, "r.")

    OD = (-50.0, 0.0)
    OE = (50.0, 0.0)
    r1 = 40.0
    r2 = 40.0

    for phi1 in linspace(0, 2 * math.pi, 10):
        bx = 0.0 + (20.0 * math.cos(phi1))
        by = 90.0 + (20.0 * math.sin(phi1))
        
        theta1, theta2 = solver_theta.solve(bx, by)
        draw_robot(ax, OD, OE, r1, r2, theta1, theta2, bx, by)

    
#==============================================================================
#     for bx in linspace(-20,20,10):
#         by = 90.0
#         theta1 = math.pi / 4.0
#         theta2 = math.pi / 2.0
#         
#         theta1, theta2 = solver_theta.solve(bx, by)
#==============================================================================
        
        #bx, by = solver_xy.solve(theta1, theta2)
        
        draw_robot(ax, OD, OE, r1, r2, theta1, theta2, bx, by)
    
    xlim(-90.0, 90.0)
    ylim(-90.0, 140.0)
    axis('equal')

#print timeit.timeit(lambda : solver_theta.solve(theta1, theta2), number = 10000)

#==============================================================================
# from sympy import Symbol, nsolve
# import sympy
# from math import *
# sympy.mpmath.mp.dps=15
# 
# theta1 = Symbol('theta1')
# theta2 = Symbol('theta2')
# 
# bx = 0.0
# by = 70.0
# f1 = sqrt((bx + 50.0 - 40.0*cos(theta2))**2.0 + (by-40*sin(theta2))**2.0) - 95.0
# f2 = sqrt((bx - 50.0 - 40.0*cos(theta1))**2.0 + (by-40*sin(theta1))**2.0) - 95.0
# 
# print nsolve((f1, f2), (theta1, theta2), (pi / 2.0, pi / 2.0))
#==============================================================================
