from __future__ import print_function
!pip install ortools
import requests
from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp
import folium
from IPython.display import display

# Coordination of our real locations

coords = [
    [79.8612, 6.9271],  # Colombo
    [80.0536, 6.9934],  # Kelaniya
    [79.9524, 6.8449]   # Moratuwa
]

# To get the real road distance and create a real distance matrix from it.

def get_distance_matrix(coords):
    base_url = "http://router.project-osrm.org/table/v1/driving/"
    loc_str = ";".join([f"{lon},{lat}" for lon, lat in coords])
    url = base_url + loc_str + "?annotations=distance,duration"
    r = requests.get(url)
    data = r.json()

    if "distances" in data and "durations" in data:
        return data["durations"], data["distances"]
    elif "durations" in data:
        return data["durations"], None
    else:
        raise ValueError("Unexpected OSRM response: " + str(data))

durations, distances = get_distance_matrix(coords)

print("Durations matrix (seconds):")
for row in durations:
    print(row)

if distances:
    print("\nDistances matrix (meters):")
    for row in distances:
        print(row)


def print_solution(data, manager, routing, solution):
    """Prints solution on console and returns route order."""
    max_route_distance = 0
    all_routes = []  # To store routes of all vehicles

    for vehicle_id in range(data['num_vehicles']):
        index = routing.Start(vehicle_id)
        plan_output = 'Route for vehicle {}:\n'.format(vehicle_id)
        route_distance = 0
        route_list = []  # Store route for this vehicle

        while not routing.IsEnd(index):
            node = manager.IndexToNode(index)
            plan_output += ' {} -> '.format(node)
            route_list.append(node)
            previous_index = index
            index = solution.Value(routing.NextVar(index))
            route_distance += routing.GetArcCostForVehicle(previous_index, index, vehicle_id)

        node = manager.IndexToNode(index)
        plan_output += '{}\n'.format(node)
        route_list.append(node)  # add depot at end
        plan_output += 'Distance of the route: {}m\n'.format(route_distance)

        print(plan_output)
        max_route_distance = max(route_distance, max_route_distance)
        all_routes.append(route_list)  # store this vehicle's route

    print('Maximum of the route distances: {}m'.format(max_route_distance))
    return all_routes


def print_solution(data, manager, routing, solution):
    """Prints solution on console and returns route order."""
    max_route_distance = 0
    all_routes = []  # To store routes of all vehicles

    for vehicle_id in range(data['num_vehicles']):
        index = routing.Start(vehicle_id)
        plan_output = 'Route for vehicle {}:\n'.format(vehicle_id)
        route_distance = 0
        route_list = []  # Store route for this vehicle

        while not routing.IsEnd(index):
            node = manager.IndexToNode(index)
            plan_output += ' {} -> '.format(node)
            route_list.append(node)
            previous_index = index
            index = solution.Value(routing.NextVar(index))
            route_distance += routing.GetArcCostForVehicle(previous_index, index, vehicle_id)

        node = manager.IndexToNode(index)
        plan_output += '{}\n'.format(node)
        route_list.append(node)  # add depot at end
        plan_output += 'Distance of the route: {}m\n'.format(route_distance)

        print(plan_output)
        max_route_distance = max(route_distance, max_route_distance)
        all_routes.append(route_list)  # store this vehicle's route

    print('Maximum of the route distances: {}m'.format(max_route_distance))
    return all_routes


def VRP():
    """Solve the CVRP problem."""
    # Instantiate the data problem.
    data = create_data_model()

    # Create the routing index manager.
    manager = pywrapcp.RoutingIndexManager(len(data['distance_matrix']),
                                           data['num_vehicles'], data['depot'])

    # Create Routing Model.
    routing = pywrapcp.RoutingModel(manager)


    # Create and register a transit callback.
    def distance_callback(from_index, to_index):
        """Returns the distance between the two nodes."""
        # Convert from routing variable Index to distance matrix NodeIndex.
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return data['distance_matrix'][from_node][to_node]

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)

    # Define cost of each arc.
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    # Add Distance constraint.
    dimension_name = 'Distance'
    routing.AddDimension(
        transit_callback_index,
        0,  # no slack
        100000,  # vehicle maximum travel distance
        True,  # start cumul to zero
        dimension_name)
    distance_dimension = routing.GetDimensionOrDie(dimension_name)
    distance_dimension.SetGlobalSpanCostCoefficient(100)

    # Setting first solution heuristic.
    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC)

    # Solve the problem.
    solution = routing.SolveWithParameters(search_parameters)

    if solution:
      return print_solution(data, manager, routing, solution)
    else:
      print("No solution found")
      return None

    # # Print solution on console.
    # if solution:
    #     print_solution(data, manager, routing, solution)


