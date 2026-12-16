import osmnx as ox

custom_filter = (
    '["highway"~"motorway|trunk|primary|secondary|tertiary|'
    'unclassified|residential|living_street|service|pedestrian|busway"]'
)


# 1. Download driveable street network (MultiDiGraph)
G = ox.graph_from_place("Delft, Netherlands", network_type="all", custom_filter=custom_filter)

# 2. Add speeds and travel times on the MultiDiGraph first
G = ox.routing.add_edge_speeds(G)
G = ox.routing.add_edge_travel_times(G)

# (Optional) If your optimization project specifically needs a simple DiGraph:
G_simple = ox.convert.to_digraph(G, weight="travel_time")

# 3. Convert MultiDiGraph edges directly to a GeoDataFrame
_, gdf_edges = ox.graph_to_gdfs(G)

# Convert list-type street names to strings so Folium tooltips don't choke
gdf_edges["name"] = gdf_edges["name"].fillna("Unnamed").astype(str)

# 4. Render and save the interactive map
m = gdf_edges.explore(
    column="length",
    cmap="viridis",
    tooltip=["name", "length", "travel_time"],
    tiles="CartoDB positron"
)
# Convert list-type columns to strings so GeoJSON serialization doesn't fail
for col in gdf_edges.columns:
    if col != "geometry" and gdf_edges[col].apply(lambda x: isinstance(x, list)).any():
        gdf_edges[col] = gdf_edges[col].astype(str)

# 4. Save as GeoJSON
gdf_edges.to_file("delft_streets.json", driver="GeoJSON")
print("Saved GeoJSON successfully!")

m.save("street_network.html")
print("Saved successfully!")