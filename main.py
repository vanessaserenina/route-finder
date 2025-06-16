import osmnx as ox  #To download and work with maps from OpenStreetMap.
import networkx as nx  #To handle graphs from ox
import folium  #To create interactive maps that can be viewed in a browser.
import tkinter as tk  #Creates GUI window.
from tkinter import messagebox  #To show pop-up error messages if there is error
import webbrowser  #To open a web browser automatically when displaying the map.
import math  #To use or math functions like sine, cosine, and square root.
import heapq  #To sort values in with lowest values being always the first (mempercepat aja)
import time  #To measure how long A* and GBFS algorithm take to run.
from geopy.geocoders import Nominatim  #To convert place names into coordinates.

place_name = "Kuala Lumpur, Malaysia"  #We set the name of the city where the map will be downloaded
print(f"Downloading map for {place_name}...")
G = ox.graph_from_place(place_name, network_type='drive')  #We download a map of Kuala Lumpur for driving roads only
print(f"Graph has {len(G.nodes())} nodes and {len(G.edges())} edges")  # Add this line
geolocator = Nominatim(user_agent="route_planner_app")  #We use nominatim to translate place names into coordinates

def haversine(lat1, lon1, lat2, lon2):  #We create a function to calculate the distance between two points on Earth using haversine formula, this will be the h(n).
    R = 6371000  #Earth's radius in meters (used for distance calculation)
    phi1, phi2 = math.radians(lat1), math.radians(lat2)  #Converts latitude of both points from degrees to radians
    dphi = math.radians(lat2 - lat1)  #We calculate the difference in latitude in radians
    dlambda = math.radians(lon2 - lon1)  #For the longtitude
    a = math.sin(dphi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlambda/2)**2  #Calculate the distance.
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))  #Get the angle between points.
    return R * c  #We multiply the angle by R to get the distance in meters.

def heuristic(u, v):  #Function to return the harversine value of two coordinate points
    y1, x1 = G.nodes[u]['y'], G.nodes[u]['x']  #Gets the latitude (y) and longitude (x) of the first point.
    y2, x2 = G.nodes[v]['y'], G.nodes[v]['x']  #Gets the latitude (y) and longitude (x) of the second point.
    return haversine(y1, x1, y2, x2)  # Uses the haversine function to estimate the distance between them.

def get_bearing(lat1, lon1, lat2, lon2):
    """Calculate the bearing between two points."""
    dlon = math.radians(lon2 - lon1)
    lat1, lat2 = math.radians(lat1), math.radians(lat2)
    y = math.sin(dlon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    bearing = math.degrees(math.atan2(y, x))
    bearing = (bearing + 360) % 360  # Normalize to 0-360
    return bearing

def get_turn_direction(prev_bearing, curr_bearing):
    """Determine turn direction based on bearing change."""
    diff = (curr_bearing - prev_bearing + 360) % 360
    if 10 <= diff <= 170:
        return "Turn right"
    elif 190 <= diff <= 350:
        return "Turn left"
    else:
        return "Continue straight"

def generate_directions(route, graph):
    """Generate textual turn-by-turn directions for a route."""
    directions = []
    total_distance = 0
    prev_bearing = None

    for i in range(len(route) - 1):
        u, v = route[i], route[i + 1]
        edge_data = graph.get_edge_data(u, v).get(0, {})
        distance = edge_data.get('length', 0) / 1000  # Convert to km
        total_distance += distance
        road_name = edge_data.get('name', 'Unnamed road')
        if isinstance(road_name, list):
            road_name = road_name[0] if road_name else 'Unnamed road'

        # Calculate bearing for the current segment
        lat1, lon1 = graph.nodes[u]['y'], graph.nodes[u]['x']
        lat2, lon2 = graph.nodes[v]['y'], graph.nodes[v]['x']
        curr_bearing = get_bearing(lat1, lon1, lat2, lon2)

        # Determine turn instruction
        if i == 0:
            instruction = f"Start on {road_name}"
        else:
            turn = get_turn_direction(prev_bearing, curr_bearing)
            instruction = f"{turn} onto {road_name}"
        directions.append(f"{instruction} for {distance:.2f} km")
        prev_bearing = curr_bearing

    directions.append(f"Arrive at destination. Total distance: {total_distance:.2f} km")
    return directions

def astar(graph, start, goal, heuristic_func, weight='length'):  #Function for the A* search algorithm to find the shortest path.
    open_set = [(0, start)]  #We create a list of nodes we have discover (calculated the f(n) but not yet decide to visit (currently start, 0 because we have only started)
    came_from = {}  #We also create an empty dictionary to track how the algorithm get into a certain node
    g_score = {start: 0}  #dictionary to track the g(n) value throughout every g(n) we have calculated in the. (fill with the start node g(n) value first)
    f_score = {start: heuristic_func(start, goal)}  #dictionary to track f(n) value throughout every f(n) we have calculated in the process. (fill with the start f(n) first which is h(n) only since the g(n) is still 0)
    closed_set = set()  #We create a set to store nodes that we have already choose to visit

    while open_set:  #As long as there are nodes that is unexplored
        current_f, current = heapq.heappop(open_set)  #We visit the node with the lowest f(n), marked by popping that node from the open_set (sudah di sort pake heapq, jadi bisa langsung di pop aja)

        #GOAL ACHIEVED ONLY
        if current == goal:  #Checks if we reached the destination node already, if yes, it will run to reconstruct the path
            path = []  #We create an empty list to store the path
            while current in came_from:  #We traces back from the goal to the start
                path.append(current)  #Add the current point to the path
                current = came_from[current]  #Move to the previous point
            path.append(start)  #Add the starting point to the path.
            path.reverse()  #We reverse the path so it goes from start to goal.
            return path  #Return the final path.

        closed_set.add(current)  #We mark the current point as checked/visited by adding it to the closed_set

        #CHECKING ALL NEIGHBORS TO OUR CURRENT NODE
        for neighbor in graph.neighbors(current):  #Look at all nearby nodes connected to the current node
            if neighbor in closed_set:  #Skips nearby points that have already been checked.
                continue
            edge_data = graph.get_edge_data(current, neighbor)  #We get the information about the road between current and neighbor (still globally)
            edge_length = edge_data.get(0, {}).get(weight, float('inf'))  #only extract the road length, assumes it’s infinite if missing.
            tentative_g_score = g_score[current] + edge_length  #Calculate the cost to reach the neighbor node from start, the g(n) of the current node added by the length of road from current to neighbor

            if neighbor not in g_score or tentative_g_score < g_score[neighbor]:  #We will record the neighbor node if it is the first time we explored it or if it was already explored through a different path previously, but exploring through this current path results in a lower g(n)
                came_from[neighbor] = current  #Record that we got to the neighbor from the current node
                g_score[neighbor] = tentative_g_score  #Update the g(n) of this neighbor using the calculated
                f_score[neighbor] = tentative_g_score + heuristic_func(neighbor, goal)  #Calculate f(n)=g(n)+h(n)
                heapq.heappush(open_set, (f_score[neighbor], neighbor))  #Add the neighbor node to the open_set list.

    raise ValueError("No path found between start and goal nodes")  #If no path is found, show an error.

def greedy_best_first_search(graph, start, goal, heuristic_func, weight='length'):  #Greedy Best-First Search algorithm function
    open_set = [(heuristic_func(start, goal), start)]
    came_from = {}
    closed_set = set()

    while open_set:
        current_h, current = heapq.heappop(open_set)
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            path.reverse()
            return path

        closed_set.add(current)

        for neighbor in graph.neighbors(current):
            if neighbor in closed_set:
                continue
            h_score = heuristic_func(neighbor, goal)  #Get the heuristic value, gbfs only uses h(n)
            if neighbor not in [n for _, n in open_set]:  #We check if the neighbor hasn’t been added to explore yet.
                came_from[neighbor] = current  #Record that we got to the neighbor from the current point.
                heapq.heappush(open_set, (h_score, neighbor))  #Add the neighbor to the list of points to explore

    raise ValueError("No path found between start and goal nodes")

def show_astar_details():
    """Open a new window to display A* route details."""
    details_window = tk.Toplevel(window)
    details_window.title("A* Route Details")
    details_window.geometry("400x500")

    # Create a frame to hold the text and scrollbar
    text_frame = tk.Frame(details_window)
    text_frame.pack(fill="both", expand=True, padx=10, pady=10)

    # Create a scrollbar
    scrollbar = tk.Scrollbar(text_frame)
    scrollbar.pack(side="right", fill="y")

    # Create a text widget for directions
    text_area = tk.Text(text_frame, wrap="word", yscrollcommand=scrollbar.set, height=20, font=('Arial', 12))
    text_area.pack(side="left", fill="both", expand=True)

    # Configure scrollbar
    scrollbar.config(command=text_area.yview)

    # Insert directions
    for i, step in enumerate(astar_directions):
        text_area.insert(tk.END, f"{i+1}. {step}\n")
    text_area.config(state='disabled')  # Make text read-only

def show_gbfs_details():
    """Open a new window to display GBFS route details."""
    details_window = tk.Toplevel(window)
    details_window.title("GBFS Route Details")
    details_window.geometry("400x500")

    # Create a frame to hold the text and scrollbar
    text_frame = tk.Frame(details_window)
    text_frame.pack(fill="both", expand=True, padx=10, pady=10)

    # Create a scrollbar
    scrollbar = tk.Scrollbar(text_frame)
    scrollbar.pack(side="right", fill="y")

    # Create a text widget for directions
    text_area = tk.Text(text_frame, wrap="word", yscrollcommand=scrollbar.set, height=20, font=('Arial', 12))
    text_area.pack(side="left", fill="both", expand=True)

    # Configure scrollbar
    scrollbar.config(command=text_area.yview)

    # Insert directions
    for i, step in enumerate(gbfs_directions):
        text_area.insert(tk.END, f"{i+1}. {step}\n")
    text_area.config(state='disabled')  # Make text read-only

def calculate_route():  #Function to plan and show the route when user clicks the button
    try:  #Catch any errors that might happen.
        start_place = entry_start_place.get()  #Gets the starting place name typed by the user
        end_place = entry_end_place.get()  #Gets the destination place name typed by the user

        start_location = geolocator.geocode(start_place)  #Converts the start place name to coordinates
        end_location = geolocator.geocode(end_place)  #Converts the end place name to coordinates

        if not start_location or not end_location:  #We check if either place couldn’t be found.
            messagebox.showerror("Error", "Could not find one or both locations.")  #Error pop up in tk
            return  #Stop the function

        start = (start_location.latitude, start_location.longitude)  #Store the start point’s latitude and longitude.
        end = (end_location.latitude, end_location.longitude)  #Store the end point’s latitude and longitude.

        orig_node = ox.distance.nearest_nodes(G, X=start[1], Y=start[0])  #Find the closest point on the map to the start coordinates.
        dest_node = ox.distance.nearest_nodes(G, X=end[1], Y=end[0])  #Find the closest point on the map to the end coordinates.

        start_time = time.time()  #We record the current time to measure how long A* takes.
        route_astar = astar(G, orig_node, dest_node, heuristic)  #Finds the shortest path using the A* algorithm.
        astar_time = time.time() - start_time  #Calculates how long A* took by subtracting the start time.

        distance_m_astar = sum(  #Add up the lengths of all roads in the A* path.
            G.get_edge_data(route_astar[i], route_astar[i+1]).get(0, {}).get('length', 0)  #Get the length of each road segment.
            for i in range(len(route_astar) - 1)  #Loop through each segment in the path.
        )
        distance_km_astar = distance_m_astar / 1000  #Convert the A* path distance from meters to kilometers.

        start_time = time.time()  #Records the time to measure how long GBFS takes
        route_gbfs = greedy_best_first_search(G, orig_node, dest_node, heuristic)
        gbfs_time = time.time() - start_time

        distance_m_gbfs = sum(
            G.get_edge_data(route_gbfs[i], route_gbfs[i + 1]).get(0, {}).get('length', 0)
            for i in range(len(route_gbfs) - 1)
        )
        distance_km_gbfs = distance_m_gbfs / 1000

        # Generate textual directions and store globally
        global astar_directions, gbfs_directions
        astar_directions = generate_directions(route_astar, G)
        gbfs_directions = generate_directions(route_gbfs, G)

        # Update result text with distances and times only
        result_text = (
            f"A* Distance: {distance_km_astar:.2f} km, Time: {astar_time:.4f} s\n"
            f"GBFS Distance: {distance_km_gbfs:.2f} km, Time: {gbfs_time:.4f} s"
        )
        distance_label.config(text=result_text)  #Updates the GUI to show the distances and times

        # Enable the details buttons
        astar_details_button.config(state='normal')
        gbfs_details_button.config(state='normal')

        route_coords_astar = [(G.nodes[node]['y'], G.nodes[node]['x']) for node in route_astar]  #Get the coordinates for the A* path (for the map display
        route_coords_gbfs = [(G.nodes[node]['y'], G.nodes[node]['x']) for node in route_gbfs]  #Gets the coordinates for the Greedy path

        m = folium.Map(location=start, zoom_start=14)  #Creates a map centered at the start point, zoomed in using folium
        folium.PolyLine(route_coords_astar, color="blue", weight=5, tooltip="A* Route").add_to(m)  #Draw the A* path in blue
        folium.PolyLine(route_coords_gbfs, color="red", weight=5, tooltip="GBFS Route", opacity=0.5).add_to(m)  #Draw the Greedy path in red, slightly transparent
        folium.Marker(location=start, tooltip="Start", icon=folium.Icon(color='green')).add_to(m)  #Add a green marker for the start point.
        folium.Marker(location=end, tooltip="End", icon=folium.Icon(color='red')).add_to(m)  #Add a red marker for the end point.

        #Preparing for the walking dotted line
        snapped_start = (G.nodes[orig_node]['y'], G.nodes[orig_node]['x'])  #Get the exact map point closest to the start
        snapped_end = (G.nodes[dest_node]['y'], G.nodes[dest_node]['x'])  #Get the exact map point closest to the end

        folium.PolyLine([start, snapped_start], color="gray", dash_array="5").add_to(m)  #Draw a dashed line from the start to the nearest map point (represent walking)
        folium.PolyLine([end, snapped_end], color="gray", dash_array="5").add_to(m)  #Draw a dashed line from the end to the nearest map point

        m.save("route_map.html")  #Save the map as an HTML file
        webbrowser.open("route_map.html")  #Opens the map in the user’s web browser

    except Exception as e:  #Catche any errors that happen while planning the route.
        messagebox.showerror("Error", f"Route planning failed.\n{e}")  #Shows a pop-up with the error message

#GUI
window = tk.Tk()  #Main GUI window.
window.title("Route Finder")  #Window title
window.geometry("450x400")  #Adjusted window size for new buttons

tk.Label(window, text="Start Place").grid(row=0, column=0, padx=10, pady=5, sticky="e")  #Start place label
entry_start_place = tk.Entry(window, width=30)  #Text box for the user to type the start place.
entry_start_place.grid(row=0, column=1)  #Text box position

tk.Label(window, text="End Place").grid(row=1, column=0, padx=10, pady=5, sticky="e")  #End place label
entry_end_place = tk.Entry(window, width=30)  #Text box for the user to type the end place.
entry_end_place.grid(row=1, column=1)

tk.Button(window, text="Plan Route", command=calculate_route, bg="lightblue").grid(row=2, column=0, columnspan=2, pady=15)  #Plan route button

# New buttons for route details
astar_details_button = tk.Button(window, text="Open A* Route Details", command=show_astar_details, state='disabled', bg="lightgreen")
astar_details_button.grid(row=3, column=0, padx=5, pady=5)

gbfs_details_button = tk.Button(window, text="Open GBFS Route Details", command=show_gbfs_details, state='disabled', bg="lightcoral")
gbfs_details_button.grid(row=3, column=1, padx=5, pady=5)

distance_label = tk.Label(window, text="Route Info: -", font=('Arial', 12), wraplength=400, justify="left")  #Create a label to show route information
distance_label.grid(row=4, column=0, columnspan=2, pady=10)  #Label position

window.mainloop()
