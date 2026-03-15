#! /usr/bin/env python3

"""
    # {Agata Mazzani}
    # {mazzani@kth.se}
"""

import math 
import numpy as np

def scara_IK(point):
    x = point[0]
    y = point[1]
    z = point[2]
    q = [0.0, 0.0, 0.0]

    l0 = 0.07
    l1 = 0.3 
    l2 = 0.35
    x_rif = x - l0 # sistema di riferimento corretto 

    q[1] = math.acos((x_rif**2 + y**2 - l1**2 -l2**2)/(2*l1*l2))
    q[0] = math.atan2(y, x_rif) - math.atan2(l2*math.sin(q[1]) , l1+l2*math.cos(q[1]))
    q[2] = z
    
    return q

def kuka_IK(point, R, joint_positions):
    point = np.array(point, dtype=float).reshape(3)   # assicura array 1D

    x = point[0]
    y = point[1]
    z = point[2]
    q = joint_positions #it must contain 7 elements
    q = np.array(joint_positions, dtype=float)
    R = np.array(R)
    tolleranza = 10000
    i = 0

    while(tolleranza > 0.01 and i < 100):
        #step1: calcolo T
        T1 = matrT(q[0], math.pi/2, 0, 0.311)
        T2 = matrT(q[1], -math.pi/2 , 0, 0)
        T3 = matrT(q[2], -math.pi/2 , 0, 0.4)    
        T4 = matrT(q[3], math.pi/2 , 0, 0)
        T5 = matrT(q[4], math.pi/2, 0, 0.39)
        T6 = matrT(q[5], -math.pi/2 , 0, 0)
        T7 = matrT(q[6], 0, 0, 0)
        T_tot = T1 @ T2 @ T3 @ T4 @ T5 @ T6 @ T7
        T_ef = T_tot @ np.array([0, 0, 0.078, 1])

        p_actual = T_ef[0:3]
        r_actual = T_tot[0:3, 0:3]

        delta_p = point - p_actual
        delta_r = 0.5*(np.cross(T_tot[0:3 , 0], R[:,0]) + np.cross(T_tot[0:3 ,1], R[:,1]) + np.cross(T_tot[0:3 ,2], R[:,2]))
        delta_x = np.concatenate((delta_p, delta_r))


        #step 3: calcolo lo jacobiano 
        J1 = col_jacobiano([0,0,1], p_actual , [0,0,0])
        J2 = col_jacobiano(T1[0:3 , 2], p_actual, T1[0:3 , 3])
        J3 = col_jacobiano((T1@T2)[0:3 , 2], p_actual, (T1@T2)[0:3 , 3])
        J4 = col_jacobiano((T1@T2@T3)[0:3 , 2], p_actual, (T1@T2@T3)[0:3 , 3])
        J5 = col_jacobiano((T1@T2@T3@T4)[0:3 , 2], p_actual, (T1@T2@T3@T4)[0:3 , 3])
        J6 = col_jacobiano((T1@T2@T3@T4@T5)[0:3 , 2], p_actual, (T1@T2@T3@T4@T5)[0:3 , 3])
        J7 = col_jacobiano((T1@T2@T3@T4@T5@T6)[0:3 , 2], p_actual, (T1@T2@T3@T4@T5@T6)[0:3 , 3])

        J = np.column_stack([J1, J2, J3, J4, J5, J6, J7])

        #step4: calcolo errore finale e controllo che sia sotto la tolleranza
        delta_q = np.linalg.pinv(J) @ delta_x
        q = q + delta_q
        tolleranza = np.linalg.norm(delta_x)
        print("Tolleranza:", tolleranza)


        i+=1


    return q


def matrT (teta , alpha , a, d):
    T = np.zeros((4,4))
    T[0][0] = math.cos(teta)
    T[1][0] = math.sin(teta)
    T[2][0] = 0
    T[3][0] = 0

    T[0][1] = -math.sin(teta)*math.cos(alpha)
    T[1][1] = math.cos(teta)*math.cos(alpha)
    T[2][1] = math.sin(alpha)
    T[3][1] = 0

    T[0][2] = math.sin(teta)*math.sin(alpha)    
    T[1][2] = -math.cos(teta)*math.sin(alpha)
    T[2][2] = math.cos(alpha)
    T[3][2] = 0

    T[0][3] = a*math.cos(teta)
    T[1][3] = a*math.sin(teta)
    T[2][3] = d
    T[3][3] = 1   

    return np.array(T)



def col_jacobiano (z, pe, pi):
    z = np.asarray(z).reshape(3)
    pe = np.asarray(pe).reshape(3)
    pi = np.asarray(pi).reshape(3)
    Jv = np.cross(z, pe - pi)
    Jw = z
    Ji = np.concatenate((Jv, Jw))
    return Ji
