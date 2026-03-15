#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# {student Agata Mazzani}
# {student mazzani}
# {student mazzani@kth.se}

from dubins import *
import math
import random

#classe per salvare i nodi 
class Node:
    def __init__(self, x, y, theta, parent=None, control=None, time=None):
        self.x = x
        self.y = y
        self.theta = theta
        self.parent = parent
        self.control = control #phi
        self.time = time

def solution(car):
    
    print(f"Start: ({car.x0:.2f}, {car.y0:.2f}), Goal: ({car.xt:.2f}, {car.yt:.2f})")
    print(f"Bounds: x[{car.xlb}, {car.xub}], y[{car.ylb}, {car.yub}]")
    print(f"Obstacles: {len(car.obs)} obstacles")
    
    # parametri -> trovare il giusto equilibrio per migliore robustezza
    MAX_ITERATIONS = 40000
    STEP_TIME = 0.2  
    GOAL_TOLERANCE = 1.0
    GOAL_BIAS = 0.15
    marginer = 0.225  # margine intorno agli ostacoli
    
    # Initialize
    start_node = Node(car.x0, car.y0, 0.0) 
    # metto il primo nodo nell'array
    nodes = [start_node]
    
    def distance(x1, y1, x2, y2):
        return math.sqrt((x2-x1)**2 + (y2-y1)**2)
    
    def collision_check(x, y): 
        # controllo bordi
        if x < car.xlb or x > car.xub or y < car.ylb or y > car.yub:
            return False
        
        # controllo ostacoli
        for ox, oy, r in car.obs:
            if distance(x, y, ox, oy) <= r + marginer:
                return False
        return True
    
    def nearest_node(x, y):
        min_dist = float('inf')
        nearest = None
        for node in nodes:
            dist = distance(node.x, node.y, x, y)
            if dist < min_dist:
                min_dist = dist
                nearest = node
        return nearest
    
    def build_tree(from_node, to_x, to_y):        
        # phi tra - pi/4 e pi/4, ne prendo solo alcuni
        controls = [0.0, math.pi/8, -math.pi/8, math.pi/6, -math.pi/6, math.pi/4, -math.pi/4]
        
        best_node = None
        best_progress = float('inf')  
        
        for control in controls:
            x, y, theta = from_node.x, from_node.y, from_node.theta
            valid_trajectory = True
            
            # Simulate for STEP_TIME seconds
            steps = int(STEP_TIME / 0.01)
            for step_i in range(steps):
                x, y, theta = step(car, x, y, theta, control)
                
                # controllo traiettoria
                if not collision_check(x, y):
                    valid_trajectory = False
                    break
            
            # controllo se e' la migliore traiettoria trovata finora
            if valid_trajectory:
                dist_to_target = distance(x, y, to_x, to_y)
                if dist_to_target < best_progress:
                    best_progress = dist_to_target
                    best_node = Node(x, y, theta, from_node, control, STEP_TIME)
        
        return best_node
    
    successful_extensions = 0
    
    for iteration in range(MAX_ITERATIONS):
        # fatto con random tra 0 e 1 quindi con percentuale, potevo farlo anche con il contatore
        if random.random() < GOAL_BIAS: #ogni tot devo andare verso il goal per evitare di perdere la direzione finale
            sample_x, sample_y = car.xt, car.yt
        else:
            sample_x = random.uniform(car.xlb, car.xub)  
            sample_y = random.uniform(car.ylb, car.yub)
        
        # nodo piu' vicino al punto campionato
        nearest = nearest_node(sample_x, sample_y)
        
        # faccio i passi per estendere l'albero
        new_node = build_tree(nearest, sample_x, sample_y)
        
        # se ho trovato un nuovo nodo
        if new_node is not None:
            nodes.append(new_node)
            successful_extensions += 1
            
            # controllo che ho raggiunto la fine
            goal_distance = distance(new_node.x, new_node.y, car.xt, car.yt)
            if goal_distance <= GOAL_TOLERANCE:
                print(f"Success! {successful_extensions} successful extensions out of {iteration+1} attempts")
                
                # ricostruisco il path con controllo e tempo
                path = []
                current = new_node
                while current is not None:
                    path.append(current)
                    current = current.parent  # prendo quello che lo ha generato
                path.reverse()

                controls = []
                times = [0.0]
                current_time = 0.0
                
                for i in range(1, len(path)):
                    controls.append(path[i].control) 
                    current_time += path[i].time #prendo il tempo, il primo tempo è sempre 0 quindi le iterazioni partono da 1
                    times.append(current_time)
                
                return controls, times
        
        # Debug progress every 500 iterations
        #if (iteration + 1) % 500 == 0:
            #print(f"RRT iteration {iteration+1}: {successful_extensions} successful extensions, {len(nodes)} nodes")
    
    print(f"Failed after {MAX_ITERATIONS} iterations. {successful_extensions} successful extensions, {len(nodes)} total nodes")
    
    return [], [0.0]  # Se non trovo soluzioni 

