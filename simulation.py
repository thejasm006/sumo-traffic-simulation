"""
SUMO Cross-Intersection Traffic Simulation
==========================================
Simulates a cross-shaped road network with a signalized central intersection.
Uses TraCI to step through the simulation and extract the macroscopic traffic
metric: average number of vehicles per edge per simulation step.

Course : Data Science and AI in Intelligent and Sustainable Mobility Systems
         M.Eng. Automatisiertes Fahren und Fahrzeugsicherheit, THI Ingolstadt
Author : Thejas Mallikarjuna
"""

import os
import sys
import subprocess
import traci
from sumolib import checkBinary
import sumolib

# check that SUMO_HOME is set so traci can find the SUMO binaries
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")


# =============================================================================
# STEP 1 - BUILD THE ROAD NETWORK
# =============================================================================

# nodes: 1 traffic-light controlled center + 4 outer endpoints (N, E, S, W)
# coordinates are in meters, so N is 200m north of Center etc.
f = open("network.nod.xml", "w")
f.write("""<nodes>
    <node id="Center" x="0" y="0" type="traffic_light"/>
    <node id="N" x="0" y="200" type="priority"/>
    <node id="E" x="200" y="0" type="priority"/>
    <node id="S" x="0" y="-200" type="priority"/>
    <node id="W" x="-200" y="0" type="priority"/>
</nodes>""")
f.close()

# edges: 2 directed edges per arm = 8 total, 2 lanes each, 50 km/h speed limit
f = open("network.edg.xml", "w")
f.write("""<edges>
    <edge id="N2C" from="N" to="Center" numLanes="2" speed="13.89"/>
    <edge id="C2S" from="Center" to="S" numLanes="2" speed="13.89"/>
    <edge id="E2C" from="E" to="Center" numLanes="2" speed="13.89"/>
    <edge id="C2W" from="Center" to="W" numLanes="2" speed="13.89"/>
    <edge id="S2C" from="S" to="Center" numLanes="2" speed="13.89"/>
    <edge id="C2N" from="Center" to="N" numLanes="2" speed="13.89"/>
    <edge id="W2C" from="W" to="Center" numLanes="2" speed="13.89"/>
    <edge id="C2E" from="Center" to="E" numLanes="2" speed="13.89"/>
</edges>""")
f.close()

# traffic light: static 120-second cycle
# each direction gets: 24s green + 3s yellow + 3s all-red = 30s per phase x 4 = 120s
# the state string has 8 characters, one per lane connection at the junction
f = open("network.tll.xml", "w")
f.write("""<tlLogics>
    <tlLogic id="Center" type="static" programID="my_program" offset="0">
        <phase duration="24" state="GGrrrrrr"/>
        <phase duration="3"  state="yyrrrrrr"/>
        <phase duration="3"  state="rrrrrrrr"/>
        <phase duration="24" state="rrGGrrrr"/>
        <phase duration="3"  state="rryyrrrr"/>
        <phase duration="3"  state="rrrrrrrr"/>
        <phase duration="24" state="rrrrGGrr"/>
        <phase duration="3"  state="rrrryyrr"/>
        <phase duration="3"  state="rrrrrrrr"/>
        <phase duration="24" state="rrrrrrGG"/>
        <phase duration="3"  state="rrrrrryy"/>
        <phase duration="3"  state="rrrrrrrr"/>
    </tlLogic>
</tlLogics>""")
f.close()

# connections: map each lane straight through the intersection only, no turns
# linkIndex maps connections to the positions in the traffic light state string
f = open("network.con.xml", "w")
f.write("""<connections>
    <connection from="N2C" to="C2S" fromLane="0" toLane="0" tl="Center" linkIndex="0"/>
    <connection from="N2C" to="C2S" fromLane="1" toLane="1" tl="Center" linkIndex="1"/>
    <connection from="E2C" to="C2W" fromLane="0" toLane="0" tl="Center" linkIndex="2"/>
    <connection from="E2C" to="C2W" fromLane="1" toLane="1" tl="Center" linkIndex="3"/>
    <connection from="S2C" to="C2N" fromLane="0" toLane="0" tl="Center" linkIndex="4"/>
    <connection from="S2C" to="C2N" fromLane="1" toLane="1" tl="Center" linkIndex="5"/>
    <connection from="W2C" to="C2E" fromLane="0" toLane="0" tl="Center" linkIndex="6"/>
    <connection from="W2C" to="C2E" fromLane="1" toLane="1" tl="Center" linkIndex="7"/>
</connections>""")
f.close()

# compile all source XML files into a single binary network file
subprocess.run([
    sumolib.checkBinary('netconvert'),
    "-n", "network.nod.xml",
    "-e", "network.edg.xml",
    "-x", "network.con.xml",
    "-i", "network.tll.xml",
    "-o", "network.net.xml"
], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


# =============================================================================
# STEP 2 - DEFINE TRAFFIC DEMAND
# =============================================================================

f = open("network.rou.xml", "w")
f.write('<routes>\n')
f.write('    <vType id="car" maxSpeed="15.0" accel="2.0" decel="3.0" length="5.0"/>\n')

# 4 straight-through routes, one per arm
f.write('    <route id="route_N" edges="N2C C2S"/>\n')
f.write('    <route id="route_E" edges="E2C C2W"/>\n')
f.write('    <route id="route_S" edges="S2C C2N"/>\n')
f.write('    <route id="route_W" edges="W2C C2E"/>\n\n')

# 50 vehicles, one every 2 seconds, rotating clockwise N -> E -> S -> W
routes_list = ["route_N", "route_E", "route_S", "route_W"]
route_index = 0

for i in range(50):
    departure_time = i * 2
    current_route = routes_list[route_index]
    f.write('    <vehicle id="veh_' + str(i) + '" type="car" route="' + current_route + '" depart="' + str(departure_time) + '"/>\n')
    route_index = route_index + 1
    # reset back to North when we have gone through all 4 directions
    if route_index == 4:
        route_index = 0

f.write('</routes>\n')
f.close()


# =============================================================================
# STEP 3 - SUMO CONFIGURATION FILE
# =============================================================================

f = open("sumo_config.sumocfg", "w")
f.write("""<configuration>
    <input>
        <net-file value="network.net.xml"/>
        <route-files value="network.rou.xml"/>
    </input>
    <time>
        <begin value="0"/>
    </time>
</configuration>""")
f.close()


# =============================================================================
# STEP 4 - RUN SIMULATION AND EXTRACT MACROSCOPIC TRAFFIC DATA
# =============================================================================

def run():
    # get all edge IDs from SUMO and keep only the real road edges
    # internal junction edges always start with ':' and are filtered out
    all_edges = traci.edge.getIDList()
    real_edges = []

    for edge in all_edges:
        if not edge.startswith(':'):
            real_edges.append(edge)

    total_cars = 0
    steps = 0

    # advance the simulation one second at a time until no vehicles remain
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()

        # at each step, count how many vehicles are on each real edge
        for e in real_edges:
            cars_on_edge = traci.edge.getLastStepVehicleNumber(e)
            total_cars = total_cars + cars_on_edge

        steps = steps + 1

    traci.close()

    # macroscopic traffic metric: average vehicles per edge per second
    edge_count = len(real_edges)
    if steps > 0:
        avg = total_cars / (edge_count * steps)
    else:
        avg = 0

    print("Simulation finished")
    print("Steps:", steps)
    print("Edges:", edge_count)
    print("Average vehicles per edge:", avg)


if __name__ == "__main__":
    # use sumo-gui for the visual interface; swap to 'sumo' for headless mode
    sumoBinary = checkBinary('sumo-gui')
    traci.start([sumoBinary, "-c", "sumo_config.sumocfg"])
    run()
