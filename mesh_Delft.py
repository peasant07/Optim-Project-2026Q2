import json
import networkx as nx

with open("delft_streets.json", "r", encoding="utf-8") as f:
    geojson = json.load(f)

G = nx.DiGraph()
node_coords = {}  # node_id -> (lon, lat)

for feature in geojson["features"]:
    props = feature["properties"]
    coords = feature["geometry"]["coordinates"]

    u = props["u"]
    v = props["v"]
    travel_time = float(props["travel_time"])
    length = float(props["length"])

    # Record intersection coordinates from line endpoints
    node_coords[u] = tuple(coords[0])
    node_coords[v] = tuple(coords[-1])

    # If parallel edges exist between (u, v), keep the fastest one
    if G.has_edge(u, v):
        if travel_time < G[u][v]["travel_time"]:
            G[u][v].update(travel_time=travel_time, length=length, name=props["name"])
    else:
        G.add_edge(u, v, travel_time=travel_time, length=length, name=props["name"])

# Attach coordinates as node attributes
for node_id, (lon, lat) in node_coords.items():
    G.nodes[node_id]["lon"] = lon
    G.nodes[node_id]["lat"] = lat

print(f"Loaded {G.number_of_nodes()} nodes and {G.number_of_edges()} directed edges.")

# import matplotlib.pyplot as plt

# fig, ax = plt.subplots(figsize=(10, 10))

# nx.draw_networkx_edges(
#     G,
#     pos=node_coords,
#     ax=ax,
#     edge_color="#2b5c8f",
#     width=0.8,
#     alpha=0.7,
#     arrows=True,
#     arrowsize=6,
# )
# nx.draw_networkx_nodes(
#     G,
#     pos=node_coords,
#     ax=ax,
#     node_size=4,
#     node_color="#d95f02",
# )

# ax.set_aspect("equal")
# ax.set_title("Delft Directed Road Network")
# ax.set_xlabel("Longitude")
# ax.set_ylabel("Latitude")
# plt.tight_layout()
# plt.savefig("delft_graph.png", dpi=300)
# plt.show()

import folium

# 1. Store curved geometry on edges during your loading loop:
#    G.add_edge(u, v, travel_time=travel_time, length=length, name=props["name"], coords=coords)

# Center map on the average coordinate of Delft nodes
avg_lat = sum(lat for _, lat in node_coords.values()) / len(node_coords)
avg_lon = sum(lon for lon, _ in node_coords.values()) / len(node_coords)

m = folium.Map(location=[avg_lat, avg_lon], zoom_start=14, tiles="CartoDB positron")

# Draw all directed edges
for u, v, data in G.edges(data=True):
    # Folium expects (lat, lon), whereas GeoJSON stores (lon, lat)
    line = [(lat, lon) for lon, lat in data["coords"]] if "coords" in data else [
        (node_coords[u][1], node_coords[u][0]),
        (node_coords[v][1], node_coords[v][0]),
    ]
    folium.PolyLine(
        line,
        color="#3388ff",
        weight=2,
        opacity=0.6,
        tooltip=f"{data.get('name', 'Unnamed')} | {data['travel_time']:.1f}s",
    ).add_to(m)

m.save("delft_network_map_EVM.html")
print("Saved interactive map to delft_network_map.html")