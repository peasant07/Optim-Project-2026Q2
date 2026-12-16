# -*- coding: utf-8 -*-
"""
Created on Tue Nov 14 13:26:18 2023

@author: abombelli
"""

import numpy as np
import pandas as pd
import os
import igraph as ig
from geopy.distance import great_circle
from scipy.spatial import distance
import random
from itertools import product
from gurobipy import Model,GRB,LinExpr,quicksum
from operator import itemgetter
import matplotlib.pyplot as plt

random.seed(42)
cwd         = os.getcwd()

plt.close('all')
axis_font  = {'fontname':'Arial', 'size':'15'}

#####################################
### Defining all initial settings ###
#####################################

# Size of square where we place all our elements
x_min, x_max = -10, 10
y_min, y_max = -10, 10
# Average speed (used to convert distances into times)
avg_speed    = 1
# lower, upper bound for earliest time a customer can be visited
te_min, te_max = 0, 60

# max target golden time / max desired response time
t_golden_min = 30
t_golden_max = 30

# lower, upper bound for latest time a customer can be visited
#tl_min, tl_max = 105, 300

# lower, upper bound for vehicle capacity (each ambulance can carry only 1 acute patient)
q_min, q_max = 1, 1

# lower, upper bound for vehicle range
#r_min, r_max = 15, 30

# lower, upper bound for vehicle fixed cost
c_min, c_max = 100, 200
# lower, upper bound for customer demand
d_min, d_max = 3, 5


# Size of fleet
N_K = 4

# Number of customers to serve
N_NA = 8 #non-acute
N_A = 2  #acute

N_H = 2

######################
### Defining depot ###
######################
H = {0:{'X':1,'Y':1}, 1:{'X':-1,'Y':-1}}

########################################
### Defining properties of customers ###
########################################

#Non-acute
NA = {}
for k in list(np.arange(N_H,N_NA+N_H)):
    t_lb = random.randint(te_min,te_max)
    NA[k] = {'X':np.round(x_min+random.random()*(x_max-x_min),1),
            'Y':np.round(y_min+random.random()*(y_max-y_min),1),
            'D': 0,
            'T_lb':t_lb,
            'T_ub':t_lb + random.randint(t_golden_min, t_golden_max)}

#Acute
A = {}
for k in list(np.arange(N_H+N_NA,N_A+N_H+N_NA)):
    t_lb = random.randint(te_min,te_max)
    A[k] = {'X':np.round(x_min+random.random()*(x_max-x_min),1),
            'Y':np.round(y_min+random.random()*(y_max-y_min),1),
            'D': 1,
            'T_lb':t_lb,
            'T_ub':t_lb + random.randint(t_golden_min, t_golden_max)}

#######################################
### Defining properties of vehicles ###
#######################################

K = {k:{'Q':random.randint(q_min,q_max),
        'C':random.randint(c_min,c_max)}
     for k in list(np.arange(1,N_K+1))}

####################################
### Defining set of time periods ###
####################################
T = []
for t in range(1,61):
    T.append(t)

##################################
### Defining full set of nodes ###
##################################
N = {**H, **NA, **A}
C = {**NA, **A}

##############################################
### Defining distance matrix between nodes ###
##############################################

keys = list(N.keys())          # actual node IDs, in a fixed order
n = len(keys)
dist_matrix = np.zeros((n, n))

for a in range(n - 1):
    for b in range(a + 1, n):
        i, j = keys[a], keys[b]
        d = np.round(distance.euclidean((N[i]['X'], N[i]['Y']),
                                        (N[j]['X'], N[j]['Y'])), 1)
        dist_matrix[a, b] = d
        dist_matrix[b, a] = d   # fill both halves

##########################################
### Defining time matrix between nodes ###
##########################################
time_matrix = dist_matrix/avg_speed

########################
### Defining subsets ###
########################

# Nodes from which node j can be reached with vehicle k (no range limit)
Delta_plus_jk = {(j, k): [i for i in N.keys() if i != j]
                 for j in N.keys() for k in K.keys()}

# Nodes reachable from node i with vehicle k (no range limit)
Delta_minus_jk = {(i, k): [j for j in N.keys() if j != i]
                  for i in N.keys() for k in K.keys()}

print(Delta_minus_jk)
##################     
### Plot nodes ###
##################
plt.close('all')
fig, ax = plt.subplots()

for d in H.keys():
    plt.plot(H[d]['X'], H[d]['Y'], marker='d', markersize=15, color='black',
             linestyle='', label='Depot' if d == min(H.keys()) else None)

for i, c in enumerate(A.keys()):
    plt.plot(A[c]['X'], A[c]['Y'], marker='s', color='red', linestyle='',
             label='Acute patients' if i == 0 else None)
    plt.text(A[c]['X'], A[c]['Y'], '%s' % (c), **axis_font)

for i, c in enumerate(NA.keys()):
    plt.plot(NA[c]['X'], NA[c]['Y'], marker='s', color='yellow', linestyle='',
             label='Non-acute patients' if i == 0 else None)
    plt.text(NA[c]['X'], NA[c]['Y'], '%s' % (c), **axis_font)

ax.set_xlim(x_min, x_max)
ax.set_ylim(y_min, y_max)
ax.set_xlabel('X', **axis_font)
ax.set_ylabel('Y', **axis_font)
ax.grid(True)
plt.legend(loc='best', framealpha=0.5)
plt.show()


#%%

###################################
### Defining optimization model ###
###################################
VRP_model = Model()

##########################
### Decision variables ###
##########################
x = {} # routing decision variables
y = {} # activation of a vehicle
t = {} # time decision variables

# Note; with Gurobi you can define all combinations of indices as a list 
# of tuples beforehand (see here the answer by Ioannis:
# https://stackoverflow.com/questions/52451928/efficient-way-to-add-
# variables-and-constraints-through-gurobi-python-without-enu)
# so that you can define a whole set of decision variables, e.g.,
# x, as a one-liner. I like for cycles a bit better here, although it is a 
# bit less efficient

for k in K.keys():
    for i in N.keys():
        for j in Delta_minus_jk[(i,k)]:
                x[i,j,k] = VRP_model.addVar(lb=0, ub=1, 
                                    vtype=GRB.BINARY, 
                                    name='x[%s,%s,%s]'%(i,j,k))
for k in K.keys():
        for h in range(N_H):
            y[k,h] = VRP_model.addVar(lb=0, ub=1, 
                                            vtype=GRB.BINARY, 
                                            name='y[%s,%s]'%(k,h))

for c in NA.keys():
    t[c] = VRP_model.addVar(lb=NA[c]['T_lb'], ub=NA[c]['T_ub'], 
                                    vtype=GRB.CONTINUOUS, 
                                    name='t[%s]'%(c))

for c in A.keys():
    t[c] = VRP_model.addVar(lb=A[c]['T_lb'], ub=A[c]['T_ub'], 
                                    vtype=GRB.CONTINUOUS, 
                                    name='t[%s]'%(c))

VRP_model.update()

###################
### Constraints ###
###################

# Every customer must be visited exactly once
C1 = VRP_model.addConstrs(((quicksum(x[i,j,k] for k in K.keys()
                                    for j in Delta_minus_jk[(i,k)]) == 1)
                                    for i in C.keys()),name='C1')

#Each vehicle can only be assigned to one hospital
C8 = VRP_model.addConstrs(((quicksum(y[k, h] for h in range(N_H)) <= 1)
                           for k in K.keys()), name = 'C8')

#Each vehicle departs from the hospital they are assigned to, only once
C2 = VRP_model.addConstrs(((quicksum(x[h,j,k] 
                           for j in Delta_minus_jk[(h,k)]) - y[k,h] == 0)
                           for k in K.keys()
                           for h in range(N_H)), name='C2')

#Each vehicle returns to only one hospital, but it doesn't matter which hospital
C3 = VRP_model.addConstrs(((quicksum(x[i,h,k] for h in range(N_H) for i in Delta_plus_jk[(h,k)]) 
                           - quicksum(y[k,h] for h in range(N_H)) == 0) 
                           for k in K.keys()), name='C3')

# Conservation of flow per customer node and vehicle
C4 = VRP_model.addConstrs(((quicksum(x[i,h,k]
                           for i in Delta_plus_jk[(h,k)]) - quicksum(x[h,j,k]
                           for j in Delta_minus_jk[(h,k)]) == 0)
                           for h in C.keys()
                           for k in K.keys()), name='C4')

# Time precedence constraints between customer nodes (considering customers
# as origins and customers but not the depot as destinations as t[0] is
# not defined:
M = 500
C5 = VRP_model.addConstrs(((t[j]- t[i] -M*x[i,j,k] >= time_matrix[i][j]-M)
                          for k in K.keys() 
                          for i in C.keys() 
                          for j in Delta_minus_jk[(i,k)] if (j!= 0 and j!=1)),
                          name='C5')

# In addition: I am using fixed M, which is not efficient. You can, for 
# every (i,j) combination, determine the smallest M you need


# Maximum load per vehicle: this is constraint (10)
# in slide 13 of the presentation
C6 = VRP_model.addConstrs(((quicksum(C[i]['D']*x[i,j,k]
                            for i in C.keys() for j in Delta_minus_jk[(i,k)]) 
                            <= K[k]['Q'])
                            for k in K.keys()),name='C6')

#Acute patients taken directly to hospital
C7 = VRP_model.addConstrs(((quicksum(x[i,j,k]
                            for j in Delta_minus_jk[(i,k)] if j not in H.keys()
                            for k in K.keys()) == 0)
                            for i in A.keys()), name = 'C7')


#Acute patients brought to hospital within golden time
C9 = VRP_model.addConstrs(((t[c] + quicksum(quicksum(x[c,h,k] for k in K.keys())*time_matrix[c][h] for h in range(N_H)) 
                            <= A[c]['T_lb'] + t_golden_min
                            ) for c in A.keys()), name = 'C9')

##########################
### Defining objective ###
##########################

# Note: you can also define all the coefficients of every decision variable
# when defining the decision variables. In that case, Gurobi already knows
# the objective basically. I personally like this approach better because
# I can define the objective function following its actual structure. In this
# case, I am replicating the objective function (1) in slide 7 of the
# presentation 
obj = LinExpr()

# First term: transportation cost due to traveled distance
C_ij = 5 # monetary units/unit distance
for k in K.keys():
    for i in N.keys():
        for j in Delta_minus_jk[(i,k)]:
            obj += C_ij*dist_matrix[i][j]*x[i,j,k]

# Second term: fixed charge cost due to activation of vehicles
for k in K.keys():
    for h in range(N_H):
        obj += K[k]['C']*y[k,h]

# Define if it is a maximization or minimization problem (IMPORTANT!),
# update model, write .lp file (not mandatory, yet recommended)
#
# Note: running this code will probably yield a solution, yet non
# practically feasible as many constraints were omitted            
VRP_model.setObjective(obj,GRB.MINIMIZE)
VRP_model.update()
VRP_model.write('VRP_example.lp') 
VRP_model.optimize()

#######################
### Post-processing ###
#######################

# Note: I have my own may to carry out post-processing, i.e.,
# retrieve decision variables from the model solution and process them.
# It is not necessarily the best approach. Please find your own way :-)

# Retrieve variable names and values
# v.varName is the name as given in the decision variable definition
# v.x is the value
solution = []
for v in VRP_model.getVars():
    solution.append([v.varName,v.x])
    
# IMPORTANT: when looking for binary variables, write >= 0.99 (or any
# number reasonably close to 1) and not == 1. The reason for that is the
# decision variables are still solution of a numerically solved linear
# system, hence a binary decision variable that is 1 can be outputted
# as 0.999999 from the optimizer
    
# Retrieve vehicle activation decision variables
active_y_variables = [(sol[0],sol[1]) for sol in solution if sol[1]>=0.99
                      and sol[0][0]=='y']
K_used             = []
for act_y in active_y_variables:
    idx_brckt_opn  = [pos for pos,char in enumerate(act_y[0]) if char=='['][0]
    idx_brckt_clsd = [pos for pos,char in enumerate(act_y[0]) if char==']'][0]
    K_used.append(int(act_y[0][idx_brckt_opn+1:idx_brckt_clsd]))

# Retrieve routing decision variables
active_x_variables = [(sol[0],sol[1]) for sol in solution if sol[1]>=0.99
                      and sol[0][0]=='x']
# Split routing decision variables per used truck
active_x_variables_K_used = {}
for k in K_used:
    temp = []
    for act_x in active_x_variables:
        # Note: we are interested in the second comma
        idx_comma      = [pos for pos,char in enumerate(act_x[0]) if char==','][1]
        idx_brckt_clsd = [pos for pos,char in enumerate(act_x[0]) if char==']'][0]
        if int(act_x[0][idx_comma+1:idx_brckt_clsd])==k:
            temp.append(act_x)
    active_x_variables_K_used[k] = temp


# Retrieve time-stamps of customer visits
active_t_variables = [(sol[0],sol[1]) for sol in solution if sol[0][0]=='t']

