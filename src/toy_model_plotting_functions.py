import numpy as np
import matplotlib.pyplot as plt
import warnings
import random
import folium
import pandas as pd
import openrouteservice
from pyomo.environ import *
from pyomo.opt import *
from pyomo.core import *
from openrouteservice import convert
from folium.features import DivIcon
from folium import IFrame

warnings.filterwarnings("ignore")
routing_key = "5b3ce3597851110001cf62486d07fd6dacd149cebecd0b4192dd0485"


def calculate_route(steps):
    """
    Constructs a sequential route from a list of origin-destination step pairs.

    Takes a collection of route segments and assembles them into a complete
    sequential route by matching origins to destinations.

    Args:
        steps (list): List of tuples containing (origin, destination) pairs
                     representing route segments. Note: This list is modified
                     in-place during execution.

    Returns:
        list: Complete route starting with 'o' and including all destinations
              in proper sequence.

    Example:
        >>> steps = [('o', 'A'), ('A', 'B'), ('B', 'C')]
        >>> calculate_route(steps)
        ['o', 'A', 'B', 'C']

    Note:
        The function modifies the input list by removing processed steps.
        If no matching step is found, the loop will terminate early.
    """
    route = ["o"]
    # Repeat until no steps left to take
    while len(steps) > 0:
        # The former destination is the last element of the current route
        former_destination = route[-1]
        # Browse through all remaining steps
        for i, (origin, destination) in enumerate(steps):
            # Skip this step if its origin and the former destination don't match
            if origin != former_destination:
                continue
            # Remove the current step
            steps.pop(i)
            # Add new destination
            route.append(destination)
            break
    return route


def number_DivIcon(color, number):
    """
    Create a custom numbered icon for map markers using FontAwesome styling.

    Generates a Folium DivIcon with a circular border and embedded number,
    styled using FontAwesome classes for consistent appearance.

    Args:
        color (str): Color for the icon circle in CSS color format
                    (e.g., '#FF0000', 'red', 'rgb(255,0,0)')
        number (int): Number to display inside the icon, automatically
                     formatted as 2-digit with leading zero if needed

    Returns:
        folium.DivIcon: Styled icon object ready for use with Folium markers

    Example:
        >>> icon = number_DivIcon('#FF0000', 5)
        >>> # Creates red circular icon with "05" displayed

    Note:
        Icon size is fixed at 150x36 pixels with anchor point at (14,40).
        Requires FontAwesome CSS to be loaded for proper styling.
    """
    icon = DivIcon(
        icon_size=(150, 36),
        icon_anchor=(14, 40),
        #             html='<div style="font-size: 18pt; align:center, color : black">' + '{:02d}'.format(num+1) + '</div>',
        html="""<span class="fa-stack " style="font-size: 12pt" >>
                    <!-- The icon that will wrap the number -->
                    <span class="fa fa-circle-o fa-stack-2x" style="color : {:s}"></span>
                    <!-- a strong element with the custom content, in this case a number -->
                    <strong class="fa-stack-1x">
                         {:02d}  
                    </strong>
                </span>""".format(color, number),
    )
    return icon


def draw_polyline_between_two_points(start_stop, end_stop, color, feature):
    """
    Draw a route polyline between two bus stops using OpenRouteService API.

    Retrieves coordinates for start and end stops, calculates the optimal
    route using OpenRouteService directions API, and adds a styled polyline
    to the specified Folium feature group.

    Args:
        start_stop (str): Name of the starting bus stop (must exist in all_stops)
        end_stop (str): Name of the ending bus stop (must exist in all_stops)
        color (str): Color for the polyline in CSS color format
        feature (folium.FeatureGroup): Folium feature group to add the polyline to

    Returns:
        None: Function adds polyline directly to the feature group

    Raises:
        IndexError: If start_stop or end_stop not found in all_stops DataFrame
        openrouteservice.exceptions.*: If API request fails

    Dependencies:
        - all_stops (DataFrame): Global DataFrame containing stop coordinates
        - routing_key (str): Global OpenRouteService API key
        - openrouteservice: External routing service library
        - folium: Mapping library

    Example:
        >>> feature_group = folium.FeatureGroup("routes")
        >>> draw_polyline_between_two_points("Stop A", "Stop B", "#FF0000", feature_group)
    """
    start_longitude = list(all_stops[all_stops["stop name"] == start_stop]["lon"])[0]
    start_latitude = list(all_stops[all_stops["stop name"] == start_stop]["lat"])[0]
    end_longitude = list(all_stops[all_stops["stop name"] == end_stop]["lon"])[0]
    end_latitude = list(all_stops[all_stops["stop name"] == end_stop]["lat"])[0]
    coords = ((start_longitude, start_latitude), (end_longitude, end_latitude))
    client = openrouteservice.Client(key=routing_key)
    res = client.directions(coords)
    geometry = client.directions(coords)["routes"][0]["geometry"]
    decoded = convert.decode_polyline(geometry)
    coords = decoded["coordinates"]
    style2 = {"fillColor": color, "color": color}
    #     folium.vector_layers.PolyLine(coords,popup='<b>Path of Vehicle</b>',color=color).add_to(base_map)
    folium.GeoJson(decoded, style_function=lambda x: style2).add_to(feature)


def plot_routes(model, n_buses, base_map, all_stops):
    """
    Visualize optimized bus routes on an interactive Folium map.

    Extracts route information from an optimization model, creates visual
    representations of bus routes with numbered stops, and adds interactive
    popups containing passenger information.

    Args:
        model: Optimization model object containing decision variables:
               - model.x: Route assignments with structure (origin, destination, bus)
               - model.v: Passenger volumes with structure (stop, bus)
        n_buses (int): Number of buses in the system
        base_map (folium.Map): Base Folium map to add routes to
        all_stops (DataFrame): DataFrame containing stop information with columns:
                              ['stop name', 'lat', 'lon']

    Returns:
        dict: Dictionary mapping bus identifiers (e.g., 'H1', 'H2') to their
              complete route sequences (list of stop names)

    Dependencies:
        - final_assignments (dict): Global dictionary containing student assignments
        - M (set/list): Global collection of school locations
        - folium: Mapping library
        - IFrame: For popup content formatting
        - random: For color generation

    Side Effects:
        - Modifies base_map by adding route visualizations
        - Prints progress messages for each bus
        - Creates interactive map elements (markers, polylines, popups)

    Example:
        >>> routes = plot_routes(optimization_model, 3, my_map, stops_df)
        >>> # Returns: {'H1': ['stop1', 'stop2'], 'H2': ['stop3'], 'H3': [...]}

    Note:
        - Generates random colors for each route
        - Creates numbered markers with detailed passenger information
        - Removes origin 'o' and final destinations from display
        - Handles both pickup stops and school drop-off locations differently
    """
    bus_number = ["H" + str(i + 1) for i in range(n_buses)]
    bus_routes = {key: [] for key in bus_number}
    for i in model.x:
        if model.x[i].value >= 0.001:
            bus = i[2]
            bus_routes[bus].append((i[0], i[1]))
    for bus in bus_routes:
        bus_routes[bus] = calculate_route(bus_routes[bus])
    get_colors = lambda n: list(
        map(lambda i: "#" + "%06x" % random.randint(0, 0xFFFFFF), range(n))
    )
    color_list = get_colors(n_buses)
    for i in range(n_buses):
        bus = "H" + str(i + 1)
        print("I am entering " + bus)
        feature = folium.FeatureGroup(bus)
        bus_routes[bus] = bus_routes[bus][1:-1]
        col = color_list[i]
        counter = 0
        for stop_num in range(len(bus_routes[bus])):
            stop = bus_routes[bus][stop_num]
            stop_wo_han = stop.replace(", Hanover, NH, USA", "")
            stop_longitude = list(all_stops[all_stops["stop name"] == stop]["lon"])[0]
            stop_latitude = list(all_stops[all_stops["stop name"] == stop]["lat"])[0]
            loc = (stop_latitude, stop_longitude)
            if stop not in M:
                res = 0
                #                 res = final_assignments[stop][0]
                rms = final_assignments[stop][
                    "Richmond Middle School, Hanover, NH, USA"
                ]
                hhs = final_assignments[stop]["Hanover High School, Hanover, NH, USA"]
                html = """<h5>Stop Name:{0}</h5>
                <br>Route Number : {1}<br>
                <br>Stop Number along route:{2}<br>
                <br>Students Picked Up<br>
                <br>Ray School : {3}<br>
                <br>Richmond Middle School : {4}<br>
                <br>Hanover High School : {5}<br>
                """.format(stop_wo_han, bus, counter + 1, res, rms, hhs)
            else:
                students_dropped_school = model.v[(stop, bus)].value * -1
                html = """<h4>Stop Name:{0}</h4>
                <br>Route Number : {1}<br>
                <br>Stop Number along route:{2}<br>
                <br>Students Dropped Off :{3}<br>
                """.format(stop_wo_han, bus, counter + 1, students_dropped_school)
            iframe = IFrame(html, width=250, height=200)
            folium.Marker(
                location=loc,
                popup="Stop:" + "{:02d}".format(counter + 1),
                icon=folium.Icon(color="white", icon_color="white"),
                markerColor=col,
            ).add_to(feature)
            folium.Marker(
                location=loc,
                popup=folium.Popup(iframe, max_width=400),
                icon=number_DivIcon(col, counter + 1),
            ).add_to(feature)
            counter += 1
        for stop_num in range(len(bus_routes[bus]) - 1):
            draw_polyline_between_two_points(
                bus_routes[bus][stop_num], bus_routes[bus][stop_num + 1], col, feature
            )
        feature.add_to(base_map)
    return bus_routes


def add_points_to_map(df, initial_map, map_color="crimson", rad=20, pop_up="Students"):
    """
    Add circular markers to a Folium map for each point in a DataFrame.

    Creates interactive circular markers on a Folium map using coordinate data
    from a DataFrame. Each marker displays popup information and can be customized
    with color and size parameters.

    Args:
        df (pandas.DataFrame): DataFrame containing location data with required columns:
                              - 'lat': Latitude coordinates
                              - 'lon': Longitude coordinates
                              - Column specified by pop_up parameter
        initial_map (folium.Map): Folium map object to add markers to
        map_color (str, optional): Color for the circular markers.
                                 Defaults to "crimson"
        rad (int, optional): Radius of the circular markers in pixels.
                           Defaults to 20
        pop_up (str, optional): Column name from df to use for popup content.
                              Defaults to 'Students'

    Returns:
        folium.Map: The modified Folium map with added circular markers

    Example:
        >>> import folium
        >>> import pandas as pd
        >>> df = pd.DataFrame({
        ...     'lat': [43.7022, 43.7041],
        ...     'lon': [-72.2896, -72.2887],
        ...     'Students': [25, 30]
        ... })
        >>> base_map = folium.Map()
        >>> updated_map = add_points_to_map(df, base_map, map_color="blue", rad=15)

    Note:
        - Markers are filled circles with both border and fill using the same color
        - Function modifies the input map object and also returns it
        - Requires folium library for map visualization
    """
    for i in range(0, len(df)):
        folium.Circle(
            location=[df.iloc[i]["lat"], df.iloc[i]["lon"]],
            popup=df.iloc[i][pop_up],
            radius=rad,
            color=map_color,
            fill=True,
            fill_color=map_color,
        ).add_to(initial_map)
    return initial_map


def get_driving_distance(stop1: str, stop2: str, distances_df):
    """
    Retrieve the driving distance in miles between two stops.

    Queries a global distances DataFrame to find the driving distance between
    two specified stops and converts the result from meters to miles.

    Args:
        stop1 (str): Name of the origin stop
        stop2 (str): Name of the destination stop

    Returns:
        float: Driving distance between the two stops in miles

    Raises:
        IndexError: If the stop pair is not found in distances_df
        KeyError: If required columns are missing from distances_df

    Dependencies:
        - distances_df (pandas.DataFrame): Global DataFrame with columns:
          - 'stop name_x': Origin stop names
          - 'stop name_y': Destination stop names
          - 'Distance in meter': Distance values in meters

    Example:
        >>> distance = get_driving_distance("Stop A", "Stop B")
        >>> print(f"Distance: {distance:.2f} miles")

    Note:
        Uses conversion factor 0.000621371 to convert meters to miles.
    """
    route = distances_df[
        (distances_df["stop name_x"] == stop1) & (distances_df["stop name_y"] == stop2)
    ]
    mile_factor = 0.000621371
    return list(route["Distance in meter"])[0] * mile_factor


def get_driving_time(stop1: str, stop2: str, distances_df):
    """
    Retrieve the driving time in seconds between two stops.

    Queries a global distances DataFrame to find the driving time between
    two specified stops.

    Args:
        stop1 (str): Name of the origin stop
        stop2 (str): Name of the destination stop

    Returns:
        float/int: Driving time between the two stops in seconds

    Raises:
        IndexError: If the stop pair is not found in distances_df
        KeyError: If required columns are missing from distances_df

    Dependencies:
        - distances_df (pandas.DataFrame): Global DataFrame with columns:
          - 'stop name_x': Origin stop names
          - 'stop name_y': Destination stop names
          - 'duration in seconds': Travel time values in seconds

    Example:
        >>> time_sec = get_driving_time("Stop A", "Stop B")
        >>> time_min = time_sec / 60
        >>> print(f"Travel time: {time_min:.1f} minutes")
    """
    route = distances_df[
        (distances_df["stop name_x"] == stop1) & (distances_df["stop name_y"] == stop2)
    ]
    return list(route["duration in seconds"])[0]


def compute_travel_distance_and_time(
    list_one, list_two, distance_dictionary, time_dictionary, distances_df
):
    """
    Compute and store travel distances and times between all stop pairs from two lists.

    Creates a comprehensive matrix of travel distances and times by calculating
    values between every combination of stops from two input lists (excluding
    identical stop pairs).

    Args:
        list_one (list): First list of stop names
        list_two (list): Second list of stop names
        distance_dictionary (dict): Dictionary to store distance values with
                                  (stop1, stop2) tuple keys
        time_dictionary (dict): Dictionary to store time values with
                              (stop1, stop2) tuple keys

    Returns:
        tuple: A tuple containing:
            - dict: Updated distance_dictionary with new distance values
            - dict: Updated time_dictionary with new time values

    Dependencies:
        - get_driving_distance(): Function to retrieve distance between two stops
        - get_driving_time(): Function to retrieve travel time between two stops

    Example:
        >>> stops_a = ["Stop A", "Stop B"]
        >>> stops_b = ["Stop C", "Stop D"]
        >>> dist_dict = {}
        >>> time_dict = {}
        >>> dist_dict, time_dict = compute_travel_distance_and_time(
        ...     stops_a, stops_b, dist_dict, time_dict
        ... )
        >>> # Result: dist_dict contains distances for all A->B combinations
        >>> # time_dict contains corresponding travel times

    Note:
        - Skips computation when stop1 equals stop2
        - Updates dictionaries in-place and also returns them
        - Computational complexity: O(n*m) where n and m are list lengths
        - May take significant time for large stop lists due to individual API calls
    """
    for stop1 in list_one:
        for stop2 in list_two:
            if stop1 != stop2:
                dis12 = get_driving_distance(stop1, stop2, distances_df)
                time12 = get_driving_time(stop1, stop2, distances_df)
                distance_dictionary.update({(stop1, stop2): dis12})
                time_dictionary.update({(stop1, stop2): time12})
    return distance_dictionary, time_dictionary


def process_initial_student_assignments(final_assignments, schools_considered):
    """
    Process student assignments and create a structured DataFrame.

    Transforms the final_assignments dictionary to use school names as keys,
    generates unique student IDs, and creates a comprehensive DataFrame
    containing student information.

    Args:
        final_assignments (dict): Dictionary with stop names as keys and
                                 lists of student counts per school as values
        schools_considered (list): List of school names to be used as keys

    Returns:
        tuple: A tuple containing:
            - pandas.DataFrame: DataFrame with columns ['Students', 'School', 'Stop']
            - list: List of stop names from final_assignments keys

    Example:
        >>> assignments = {'Stop A': [2, 3], 'Stop B': [1, 0]}
        >>> schools = ['School 1', 'School 2']
        >>> students_df, stops = process_student_assignments(assignments, schools)
    """
    # Transform final_assignments to use school names as keys
    for key in final_assignments:
        new_key = {
            schools_considered[school]: final_assignments[key][school]
            for school in range(len(schools_considered))
        }
        final_assignments[key] = new_key

    # Initialize lists for student data
    student_id = []
    student_school = []
    student_stop = []
    idx = 0

    # Process each stop and school combination
    for stop in final_assignments:
        for school in final_assignments[stop]:
            if final_assignments[stop][school]:
                student_idx = list(range(final_assignments[stop][school]))
                st_idx = [i + idx + 1 for i in student_idx]
                st_idx = ["student" + str(i) for i in st_idx]
                student_id.append(st_idx)
                student_school.append([school] * len(student_idx))
                student_stop.append([stop] * len(student_idx))
                idx += len(student_idx)

    # Flatten the lists
    student_id = [item for sublist in student_id for item in sublist]
    student_school = [item for sublist in student_school for item in sublist]
    student_stop = [item for sublist in student_stop for item in sublist]

    # Create DataFrame
    students = pd.DataFrame(
        list(zip(student_id, student_school, student_stop)),
        columns=["Students", "School", "Stop"],
    )

    stops = list(final_assignments.keys())

    return students, stops


def setup_optimization_sets(
    students, stops_considered, schools_considered, distances_df, buses=None
):
    """
    Set up all parameters required for the School Bus Routing Problem (SBRP) optimization.

    Creates comprehensive parameter sets including nodes, arcs, distance matrices,
    student-school assignments, and constraint parameters for the optimization model.

    Args:
        students (pandas.DataFrame): DataFrame with columns ['Students', 'School', 'Stop']
        stops_considered (list): List of bus stop names to consider
        schools_considered (list): List of school names
        buses (list, optional): List of bus identifiers. Defaults to ["H1", "H2"]

    Returns:
        dict: Dictionary containing all SBRP input parameters with keys:
            - S: Set of students
            - M: Set of schools
            - N_prime: All nodes (origin + stops + schools + destination)
            - K: Set of buses
            - G_ms: Student-school assignment matrix
            - d_is: Student-stop distance matrix
            - C_m: Student count per school
            - delta_t_ij: Travel time matrix
            - A: All arcs
            - N: Stop nodes
            - b_ik: Node balance constraints
            - A_1 through A_6: Different arc types
            - e_is_valid: Valid stop-student assignments
            - G_ms_valid: Valid student-school assignments

    Dependencies:
        - compute_travel_distance_and_time(): Function to calculate distances and times
        - Global constants and parameters

    Example:
        >>> params = setup_optimization_parameters(students_df, stops_list, schools_list)
        >>> # Use params for optimization model setup
    """
    if buses is None:
        buses = ["H1", "H2"]

    ######################################################################
    # Define basic sets
    K = buses  # bus routes
    S = list(students["Students"])  # set of students
    o = ["o"]  # the origin node
    d = ["d"]  # the destination node
    N = stops_considered  # stop nodes
    M = schools_considered
    N_prime = o + N + M + d  # all nodes

    # Define arc sets
    A_1 = [("o", i) for i in N]  # o-stop
    A_2 = [(i, j) for i in N for j in N if i != j]  # stop-stop
    A_3 = [(i, j) for i in N for j in M]  # stop-school
    A_4 = [(i, j) for i in M for j in M if i != j]  # school-school
    A_5 = [(i, j) for i in M for j in N]  # school-stop
    A_6 = [(school, "d") for school in schools_considered]  # school-d
    A = A_1 + A_2 + A_3 + A_4 + A_5 + A_6

    # Initialize distance dictionaries
    dis_o_stop = {u: 0 for u in A_1}
    dis_school_d = {u: 0 for u in A_6}
    ######################################################################

    # Initialize distance and time dictionaries
    G_ms = {}
    stop_to_stop_dis = {}
    stop_to_stop_time = {}
    stop_to_school_dis = {}
    stop_to_school_time = {}
    between_schools_dis = {}
    between_schools_time = {}
    school_to_stop_dis = {}
    school_to_stop_time = {}

    # Create student-school assignment matrix
    for s in S:
        for m in M:
            if list(students[students["Students"] == s]["School"]) == [m]:
                G_ms.update({(m, s): 1})
            else:
                G_ms.update({(m, s): 0})

    G_ms_valid = {k for k, v in G_ms.items() if v == 1}

    # Create student-stop assignments
    student_to_stop = []
    for i, j in zip(list(students["Students"]), list(students["Stop"])):
        student_to_stop.append((i, j))

    # Create student-stop distance matrix
    d_is = {}
    for i in N:
        for s in S:
            if (s, i) in student_to_stop:
                dist = 0.25
            else:
                dist = 999999
            d_is.update({(s, i): dist})

    # Create node balance constraints
    Q_i = {}
    for i in N_prime:
        if i == "o":
            val = 1
        elif i == "d":
            val = -1
        else:
            val = 0
        Q_i.update({i: val})

    # Update G_ms again (seems redundant but keeping original structure)
    for s in S:
        for m in M:
            if list(students[students["Students"] == s]["School"]) == [m]:
                G_ms.update({(m, s): 1})
            else:
                G_ms.update({(m, s): 0})

    # Count students per school
    L_m = dict(students["School"].value_counts())

    # Compute travel distances and times
    stop_to_stop_dis, stop_to_stop_time = compute_travel_distance_and_time(
        N, N, stop_to_stop_dis, stop_to_stop_time, distances_df
    )
    stop_to_school_dis, stop_to_school_time = compute_travel_distance_and_time(
        N, M, stop_to_school_dis, stop_to_school_time, distances_df
    )
    between_schools_dis, between_schools_time = compute_travel_distance_and_time(
        M, M, between_schools_dis, between_schools_time, distances_df
    )
    school_to_stop_dis, school_to_stop_time = compute_travel_distance_and_time(
        M, N, school_to_stop_dis, school_to_stop_time, distances_df
    )

    # Combine all distance and time dictionaries
    total_dis = {
        **dis_o_stop,
        **dis_school_d,
        **stop_to_stop_dis,
        **stop_to_school_dis,
        **between_schools_dis,
        **school_to_stop_dis,
    }
    delta_t_ij = {
        **dis_o_stop,
        **dis_school_d,
        **stop_to_stop_time,
        **stop_to_school_time,
        **between_schools_time,
        **school_to_stop_time,
    }

    # Define constant bounds
    rsbrp_model_parameters = {
        "C": 72,
        "T": 4020,
        "D": 0.3,
        "big_M": 100000,
        "L_m": L_m,
        "Q_i": Q_i,
        "delta_t_ij": delta_t_ij,
        "G_ms_valid": G_ms_valid,
        "G_ms": G_ms,
        "A_1": 19,
        "B_1": 2.6,
        "A_2": 29,
        "B_2": 1.9,
    }

    # Create valid assignments
    valid_stop_student_assignments = [
        (n, s) for (s, n), dist in d_is.items() if dist < rsbrp_model_parameters["D"]
    ]

    # Package all parameters
    rsbrp_sets = {
        "S": S,
        "M": M,
        "N_prime": N_prime,
        "K": K,
        "d_is": d_is,
        "A": A,
        "N": N,
        "A_1": A_1,
        "A_2": A_2,
        "A_3": A_3,
        "A_4": A_4,
        "A_5": A_5,
        "A_6": A_6,
        "e_is_valid": valid_stop_student_assignments,
        "G_ms_valid": G_ms_valid,
    }

    return (rsbrp_sets, rsbrp_model_parameters)


def create_map_visualization(nodes, stops_considered, schools_considered):
    """
    Create an interactive Folium map with bus stops and schools marked.

    Generates a Folium map centered on Hanover with visual markers for
    bus stops and schools using different colors and styling.

    Args:
        nodes (pandas.DataFrame): DataFrame containing location data with columns:
                                 ['stop name', 'lat', 'lon']
        stops_considered (list): List of bus stop names to display
        schools_considered (list): List of school names to display

    Returns:
        tuple: A tuple containing:
            - folium.Map: Interactive map with marked locations
            - pandas.DataFrame: Combined DataFrame of stops and schools with coordinates

    Dependencies:
        - add_points_to_map(): Function to add circular markers to map
        - folium: Mapping library

    Example:
        >>> map_obj, locations_df = create_map_visualization(nodes_df, stops_list, schools_list)
        >>> map_obj.save('bus_route_map.html')

    Note:
        - Map is centered on Hanover coordinates [43.7199, -72.2657]
        - Bus stops are marked in default color (crimson)
        - Schools are marked in green
        - Uses CartoDB positron tiles for clean appearance
    """
    # Filter nodes for stops and schools
    stp = nodes[nodes["stop name"].isin(stops_considered)]
    sch = nodes[nodes["stop name"].isin(schools_considered)]
    all_stops = pd.concat([stp, sch])

    # Create base map centered around Hanover
    m = folium.Map(
        location=[43.7199, -72.2657], zoom_start=15, tiles="CartoDB positron"
    )

    # Add locations of bus stops and schools
    add_points_to_map(stp, m, rad=20, pop_up="stop name")
    add_points_to_map(sch, m, map_color="green", rad=20, pop_up="stop name")

    return m, all_stops
