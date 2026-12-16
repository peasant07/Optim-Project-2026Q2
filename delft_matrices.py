import json
import networkx as nx
import numpy as np

##############################################
### 1. Load directed road network from JSON ###
##############################################
with open("delft_streets.json", "r", encoding="utf-8") as f:
    geojson = json.load(f)

G = nx.DiGraph()
node_coords = {}  # osm_id -> (lon, lat)

for feature in geojson["features"]:
    props = feature["properties"]
    coords = feature["geometry"]["coordinates"]

    u = int(props["u"])
    v = int(props["v"])
    travel_time = float(props["travel_time"])
    length = float(props["length"])

    node_coords[u] = tuple(coords[0])
    node_coords[v] = tuple(coords[-1])

    # Keep the fastest directed edge if parallel edges exist between (u, v)
    if G.has_edge(u, v):
        if travel_time < G[u][v]["travel_time"]:
            G[u][v].update(travel_time=travel_time, length=length)
    else:
        G.add_edge(u, v, travel_time=travel_time, length=length)

largest_scc = max(nx.strongly_connected_components(G), key=len)
G = G.subgraph(largest_scc).copy()

##############################################
### 2. Define 0-indexed node dictionary N  ###
##############################################
osm_nodes = list(G.nodes())
node_to_idx = {osm_id: idx for idx, osm_id in enumerate(osm_nodes)}

N = {
    idx: {
        "osm_id": osm_id,
        "X": node_coords[osm_id][0],  # longitude
        "Y": node_coords[osm_id][1],  # latitude
    }
    for idx, osm_id in enumerate(osm_nodes)
}

##############################################
### 3. Define distance matrix (meters)     ###
##############################################
n = len(N)
dist_matrix = np.full((n, n), 1e9)
np.fill_diagonal(dist_matrix, 0.0)

for u, lengths in nx.all_pairs_dijkstra_path_length(G, weight="length"):
    i = node_to_idx[u]
    for v, d in lengths.items():
        dist_matrix[i, node_to_idx[v]] = d

dist_matrix = np.round(dist_matrix, 1)

# print(dist_matrix)
print(N[0])

# ##############################################
# ### 4. Define time matrix (seconds)        ### NOT NEEDED ATM
# ##############################################
# time_matrix = np.full((n, n), 1e9)
# np.fill_diagonal(time_matrix, 0.0)

# for u, times in nx.all_pairs_dijkstra_path_length(G, weight="travel_time"):
#     i = node_to_idx[u]
#     for v, t in times.items():
#         time_matrix[i, node_to_idx[v]] = t

# time_matrix = np.round(time_matrix, 1)

# ##############################################
# ### 5. Define vehicle fleet K & subsets    ### NOT NEEDED ATM
# ##############################################
# # Example fleet with maximum range R in meters
# K = {
#     0: {"R": 1500.0},
#     1: {"R": 3000.0},
# }

# # Nodes from which we can reach node j using vehicle k
# Delta_plus_jk = {
#     (j, k): [
#         i for i in N.keys()
#         if i != j and dist_matrix[i, j] <= K[k]["R"]
#     ]
#     for j in N.keys()
#     for k in K.keys()
# }

# # Nodes we can reach from node j using vehicle k
# Delta_minus_jk = {
#     (j, k): [
#         i for i in N.keys()
#         if i != j and dist_matrix[j, i] <= K[k]["R"]
#     ]
#     for j in N.keys()
#     for k in K.keys()
# }

##############################################
### Quick verification                     ###
##############################################
print(f"Nodes (N): {len(N)}, with {np.count_nonzero((dist_matrix > 0) & (dist_matrix < 1e9))} non-zero elements")
print(f"Directed edges: {G.number_of_edges()}")
print(f"dist_matrix shape: {dist_matrix.shape} (meters)")
# print(f"time_matrix shape: {time_matrix.shape} (seconds)")
# print(
#     f"Node 0 (OSM {N[0]['osm_id']}) | Vehicle 0: "
#     f"{len(Delta_plus_jk[(0, 0)])} inbound, {len(Delta_minus_jk[(0, 0)])} outbound"
#     )

def get_nearest_node(target_lon, target_lat, N_dict):
    best_idx = None
    min_dist_sq = float("inf")
    for idx, data in N_dict.items():
        # Euclidean approximation is plenty accurate for snapping within a single city
        dist_sq = (data["X"] - target_lon)**2 + (data["Y"] - target_lat)**2
        if dist_sq < min_dist_sq:
            min_dist_sq = dist_sq
            best_idx = idx
    return best_idx

# Example: Snap Reinier de Graaf hospital coordinates to nearest node
hospital_node = get_nearest_node(4.339167, 51.998333, N)
HOSPITAL = hospital_node
PATIENTS = [562, 13, 5000, 3081, 741, 758, 4320]

# Initialize all nodes as normal intersections
for idx in N:
    N[idx]["role"] = "intersection"

# Assign specific roles
N[HOSPITAL]["role"] = "hospital"
for p in PATIENTS:
    N[p]["role"] = "patient"

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import networkx as nx

# 1. Helper: Reconstruct exact street path between two 0-indexed nodes
def get_leg_route(start_idx, end_idx, weight="length"):
    u_osm = N[start_idx]["osm_id"]
    v_osm = N[end_idx]["osm_id"]
    osm_path = nx.shortest_path(G, source=u_osm, target=v_osm, weight=weight)
    return [node_to_idx[osm_id] for osm_id in osm_path]

# 2. Case B: Greedy Nearest-Neighbor heuristic for multi-stop ordering
def solve_multi_stop_heuristic(start_idx, patient_indices, end_idx, cost_matrix):
    unvisited = set(patient_indices)
    current = start_idx
    stops = [current]

    while unvisited:
        next_node = min(unvisited, key=lambda node: cost_matrix[current, node])
        stops.append(next_node)
        unvisited.remove(next_node)
        current = next_node

    stops.append(end_idx)
    total_cost = sum(cost_matrix[stops[k], stops[k + 1]] for k in range(len(stops) - 1))
    return stops, round(total_cost, 1)

# --- Compute the route ---
# Ensure PATIENTS is a list (works whether PATIENTS was defined as a single int or a list)
patient_list = PATIENTS if isinstance(PATIENTS, list) else [PATIENTS]

# Get the stop order (Hospital -> Patients -> Hospital) using dist_matrix (meters)
best_stops, total_meters = solve_multi_stop_heuristic(
    start_idx=HOSPITAL,
    patient_indices=patient_list,
    end_idx=HOSPITAL,
    cost_matrix=dist_matrix
)

# Stitch together the turn-by-turn nodes for every leg
full_route_idx = []
for k in range(len(best_stops) - 1):
    leg_path = get_leg_route(best_stops[k], best_stops[k + 1], weight="length")
    if k > 0:
        leg_path = leg_path[1:]  # Avoid duplicating shared junction nodes
    full_route_idx.extend(leg_path)

# --- Plot the network, route, and markers ---
segments = [feature["geometry"]["coordinates"] for feature in geojson["features"]]

fig, ax = plt.subplots(figsize=(10, 10))

# Plot the Delft road network in light gray
lc = LineCollection(segments, colors="lightgray", linewidths=0.7, zorder=1)
ax.add_collection(lc)

# Plot the minimum-distance route in green
route_coords = [(N[idx]["X"], N[idx]["Y"]) for idx in full_route_idx]
rx, ry = zip(*route_coords)
ax.plot(
    rx, ry,
    color="green", linewidth=2.5,
    label=f"Shortest Route ({total_meters} m)", zorder=2
)

# Plot Hospital as a Red 'X'
ax.scatter(
    N[HOSPITAL]["X"], N[HOSPITAL]["Y"],
    color="red", marker="X", s=150, linewidths=1.5, label="Hospital", zorder=3
)

# Plot Patients as Blue Circles
pat_x = [N[p]["X"] for p in patient_list]
pat_y = [N[p]["Y"] for p in patient_list]
ax.scatter(
    pat_x, pat_y,
    color="blue", marker="o", s=80, label="Patients", zorder=3
)

# Optional: Number the patients in the order they are visited (1, 2, 3...)
for visit_num, stop_idx in enumerate(best_stops[1:-1], start=1):
    ax.annotate(
        str(visit_num),
        (N[stop_idx]["X"], N[stop_idx]["Y"]),
        textcoords="offset points", xytext=(6, 6),
        fontsize=9, fontweight="bold", color="darkblue", zorder=4
    )

ax.autoscale()
ax.set_aspect("equal")
ax.set_xlabel("Longitude")
ax.set_ylabel("Latitude")
ax.set_title("Delft Ambulance Network - Minimum Distance Route")
ax.legend()
plt.tight_layout()
plt.show()

