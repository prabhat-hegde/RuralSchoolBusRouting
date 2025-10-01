from pyomo.environ import *
from pyomo.opt import *
from pyomo.core import *
import cloudpickle
import os


def generate_SBRSP_instance(model_sets, model_parameters):
    """
    Creates a complete model instance of the rural school bus routing and scheduling model.

    Params
    ------
    model_sets : dict
        Dictionary containing all sets needed to instantiate the model
    model_parameters : dict
        Dictionary containing model parameters

    Output
    ------
    model : ConcreteModel
        A complete Pyomo model instance for the SBRSP problem
    """

    # Read in all sets needed to instantiate the model.
    print("#####Step 0 - Read in sets of the model instance#####")
    N = model_sets["N"]
    M = model_sets["M"]
    S = model_sets["S"]
    K = model_sets["K"]
    A_1 = model_sets["A_1"]
    A_2 = model_sets["A_2"]
    A_3 = model_sets["A_3"]
    A_4 = model_sets["A_4"]
    A_5 = model_sets["A_5"]
    A_6 = model_sets["A_6"]
    A = model_sets["A"]
    N_prime = model_sets["N_prime"]
    e_is_valid = model_sets["e_is_valid"]
    print("#####Step 1 - Read in parameters of the model instance#####")

    delta_t_ij = model_parameters["delta_t_ij"]
    Q_i = model_parameters["Q_i"]
    G_ms_valid = model_parameters["G_ms_valid"]
    G_ms = model_parameters["G_ms"]
    L_m = model_parameters["L_m"]
    # Instantiate Model
    print("#####Step 2 - Instantiate model#####")
    model = ConcreteModel()
    model.dual = Suffix(direction=Suffix.IMPORT)

    print("#####Step 3 - Generate necessary decision variables#####")
    # Create necessary decision variables
    model.x = Var(A, K, within=Binary)
    model.v = Var(M, K, within=NonNegativeReals)
    model.t = Var(N_prime, K, within=NonNegativeReals)
    model.r = Var(N_prime, K, within=Binary)
    model.w = Var(A, K, within=NonNegativeReals)
    model.p = Var(S, K, within=NonNegativeReals)
    model.d = Var(S, K, within=NonNegativeReals)
    model.t_delta = Var(S, K, within=NonNegativeReals)
    model.e = Var(e_is_valid, K, within=Binary)
    model.tau = Var(e_is_valid, K, within=NonNegativeReals)
    model.kappa = Var(G_ms_valid, K, within=NonNegativeReals)

    print("#####Step 4 - Define objective function#####")
    # (Equation 1)
    model.f = Objective(
        expr=sum([(model.t_delta[s, k]) for s in S for k in K]), sense=minimize
    )

    model.bus = ConstraintList()

    # Step 3: Add constraints
    print("#####Step 5 - Add constraints to model instance#####")
    model = add_bus_arc_index_constraints(model, model_parameters, A, K, delta_t_ij)
    model = add_all_nodes_bus_constraints(
        model, model_parameters, N_prime, N, M, A, K, Q_i
    )
    model = add_school_bus_index_constraints(
        model, model_parameters, N, M, S, K, G_ms_valid, G_ms, e_is_valid
    )
    model = add_stop_bus_constraints(model, model_parameters, N, S, K, e_is_valid)
    model = add_bus_constraints(model, model_parameters, N, M, K, A_1)
    model = add_student_constraints(model, model_parameters, N, S, K, e_is_valid)
    model = add_school_constraints(model, model_parameters, M, K, L_m)
    model = add_stopsschool_bus_index_constraints(
        model, model_parameters, N, M, S, K, A
    )
    model = add_arcs_except_od_constraints(
        model, model_parameters, A_1, A_2, A_3, A_4, A_5, A_6, N, M, S, K, e_is_valid
    )
    model = add_stop_bus_student_index_constraint(
        model, model_parameters, N, K, S, e_is_valid
    )

    model = add_school_bus_student_index_constraint(
        model, model_parameters, N, M, S, K, G_ms, e_is_valid
    )
    model = add_link_travel_time_pick_up_constraint(
        model, model_parameters, S, K, A_2, A_3, delta_t_ij, e_is_valid
    )
    model = add_link_travel_time_drop_off_constraint(
        model, model_parameters, A_4, A_5, A_6, K, delta_t_ij
    )
    model = add_student_pick_up_time_constraint(
        model, N, S, K, model_parameters, e_is_valid
    )
    model = add_student_drop_off_time_constraint(
        model, model_parameters, N, M, S, K, G_ms, e_is_valid, G_ms_valid
    )
    model = no_additional_pick_up_after_drop_off_constraint(
        model, model_parameters, M, N, K, S, G_ms, e_is_valid
    )
    model = add_student_schoolbus_constraint(
        model, N, S, K, model_parameters, e_is_valid
    )

    return model


def add_stop_bus_student_index_constraint(model, constant_bounds, N, K, S, e_is_valid):
    """
    Add constraints linking student-stop-bus assignments to stop-bus route assignments.

    This function ensures that a student can only be assigned to a specific stop and bus
    combination (e[i,s,k]) if that stop is actually visited by that bus route (r[i,k]).

    Parameters
    ----------
    model : optimization model object
        The optimization model containing decision variables and constraints.
        Must have attributes:
        - bus: constraint container
        - e[i,s,k]: binary variable indicating if student s is assigned to stop i on bus k
        - r[i,k]: binary variable indicating if bus k visits stop i
    constant_bounds : object
        Constant bounds object (unused in current implementation but kept for interface consistency)
    N : iterable
        Set of stop indices
    K : iterable
        Set of bus indices
    S : iterable
        Set of student indices (unused in current implementation but kept for interface consistency)
    e_is_valid : list of tuples
        List of valid (stop, student) pairs, where each tuple is (stop_index, student_index).
        Only these combinations are considered for constraint generation.

    Returns
    -------
    model : optimization model object
        The modified model with added constraints

    Constraints Added
    -----------------
    For each stop i, bus k, and valid student s at stop i:
        e[i,s,k] <= r[i,k]

    This ensures students can only be assigned to stop-bus combinations where
    the bus actually visits that stop.

    Notes
    -----
    - Commented code suggests alternative formulations linking e[i,s,k] with
      additional variables p[i,s] (student-stop assignment) and q[s,k] (student-bus assignment)
    - Current implementation only filters valid students per stop to reduce constraint count
    """
    for i in N:
        for k in K:
            valid_students = [s for (n, s) in e_is_valid if n == i]
            for s in valid_students:
                model.bus.add(model.e[i, s, k] <= model.r[i, k])

    return model


def add_bus_arc_index_constraints(model, model_parameters, A, K, delta_t_ij):
    """
    Adds bus arc index constraints to the model formulation.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    A : set
        Set of arcs in the network
    K : set
        Set of buses
    delta_t_ij : dict
        Travel time between nodes i and j

    Output
    ------
    model : ConcreteModel
        The updated model with added bus arc index constraints
    """
    for a in A:
        for k in K:
            # Constraint - Force w to be 0 based on x (Equation 19)
            model.bus.add(model.w[a, k] <= model_parameters["C"] * model.x[a, k])

            # Constraint - correlate r and x (Equation 8)
            model.bus.add(model.r[a[0], k] + model.r[a[1], k] >= 2 * model.x[a, k])

    return model


def add_all_nodes_bus_constraints(model, model_parameters, N_prime, N, M, A, K, Q_i):
    """
    Adds flow balance constraints for all nodes including stops in the bus routing model.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    N_prime : set
        Set of all nodes including stops
    N : set
        Set of bus stops
    M : set
        Set of schools
    A : set
        Set of arcs in the network
    K : set
        Set of buses
    Q_i : dict
        Flow balance parameter for node i and bus k

    Output
    ------
    model : ConcreteModel
        The updated model with added flow balance constraints
    """
    for i in N_prime:
        for k in K:
            # Constraint - Flow Balance Constraint (Equation 7)
            model.bus.add(
                sum([model.x[i, j, k] for j in (N + M + ["d"]) if (i, j) in A])
                - sum([model.x[j, i, k] for j in (N + M + ["o"]) if (j, i) in A])
                == Q_i[i]
            )

    return model


def add_school_bus_index_constraints(
    model, model_parameters, N, M, S, K, G_ms_valid, G_ms, e_is_valid
):
    """
    Adds school bus index constraints to relate student pickups to bus load at schools.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    N : set
        Set of bus stops
    M : set
        Set of schools
    S : set
        Set of students
    K : set
        Set of buses
    G_ms_valid : set
        Set of valid combinations of schools and students
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with added school bus index constraints
    """
    valid_stops = {s: [n for (n, student) in e_is_valid if student == s] for s in S}
    # S_i: For each stop i, get the set of students that can be picked up there
    S_i = {i: [s for (stop, s) in e_is_valid if stop == i] for i in N}

    # S_m: For each school m, get the set of students assigned to that school
    S_m = {m: [s for (school, s) in G_ms_valid if school == m] for m in M}
    for m in M:
        for k in K:
            model.bus.add(
                sum(
                    G_ms[(m, s)] * sum(model.e[i, s, k] for i in valid_stops[s])
                    for s in S
                )
                == model.v[m, k]
            )
    return model


def add_stop_bus_constraints(model, model_parameters, N, S, K, e_is_valid):
    """
    Adds stop bus constraints for bus scheduling and student pickup logic.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    N : set
        Set of bus stops
    S : set
        Set of students
    K : set
        Set of buses
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with added stop bus constraints
    """
    for i in N:
        for k in K:
            valid_students = [s for (n, s) in e_is_valid if n == i]

            # Constraint - Set up start time for the bus (Equation 2)
            model.bus.add(
                model.t[i, k] <= model_parameters["T"] * (1 - model.x["o", i, k])
            )

            # Constraint - If there is no student picked up at a stop, do not go to the stop (Equation 10)
            model.bus.add(
                model.r[i, k] <= sum(model.e[i, s, k] for s in valid_students)
            )

    return model


def add_bus_constraints(model, model_parameters, N, M, K, A_1):
    """
    Adds general bus constraints for travel time limits, route logic, and student balance.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    N : set
        Set of bus stops
    M : set
        Set of schools
    K : set
        Set of buses

    Output
    ------
    model : ConcreteModel
        The updated model with added bus constraints
    """
    for k in K:
        # Constraint - Maximum travel time for each bus (Equation 3)
        model.bus.add(model.t["d", k] <= model_parameters["T"])
        # Constraint - Each Bus can travel to the destination from only one school
        model.bus.add(sum([model.x[m, "d", k] for m in M]) == model.r["d", k])
        # Constraint - Bus shouldn't go back and forth from origin to a stop
        model.bus.add(
            sum([model.x["o", i, k] for i in N if ("o", i) in A_1]) == model.r["o", k]
        )

        # # Constraint - Each bus has to start at the origin (Equation 4.1)
        # model.bus.add(sum([model.r["o", k] for m in M]) == 1)

        # # Constraint - Each bus has to start at end at the destination (Equation 4.2)
        # model.bus.add(sum([model.r["d", k] for m in M]) == 1)

        # Constraint - Journey time from origin to any stop is 0 - dummy node (Not defined in paper)
        model.bus.add(model.t["o", k] == 0)

    return model


def add_student_constraints(model, model_parameters, N, S, K, e_is_valid):
    """
    Adds student constraints to ensure each student is assigned to exactly one stop and one bus.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    N : set
        Set of bus stops
    S : set
        Set of students
    K : set
        Set of buses
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with added student constraints
    """
    for s in S:
        # Find all valid stops for student s
        valid_stops = [n for (n, student) in e_is_valid if student == s]

        # Constraint - Each student must be assigned to exactly one stop and one bus (Equation 16)
        model.bus.add(sum(sum(model.e[i, s, k] for i in valid_stops) for k in K) == 1)

    return model


def add_school_constraints(model, model_parameters, M, K, L_m):
    """
    Adds school constraints to ensure the correct number of students are delivered to each school.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    M : set
        Set of schools
    K : set
        Set of buses
    L_m : dict
        Number of students that must be delivered to each school m

    Output
    ------
    model : ConcreteModel
        The updated model with added school constraints
    """
    for m in M:
        # Constraint - Total students delivered to school m across all buses equals required number (Equation 6)
        model.bus.add(sum([model.v[m, k] for k in K]) == L_m[m])

    return model


def add_stopsschool_bus_index_constraints(model, model_parameters, N, M, S, K, A):
    """
    Adds constraints linking bus stops, schools, and bus routing decisions.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    N : set
        Set of bus stops
    M : set
        Set of schools
    S : set
        Set of students
    K : set
        Set of buses
    A : set
        Set of arcs in the network

    Output
    ------
    model : ConcreteModel
        The updated model with added stops/school bus index constraints
    """
    for i in N + M:
        for k in K:
            # Constraint - If bus k stops at i, it can only go to one other location (Equation 9)
            model.bus.add(
                sum([model.x[i, j, k] for j in (N + M + ["d"]) if (i, j) in A])
                == model.r[i, k]
            )

            # Constraint - If bus k does not stop at i, then corresponding time is 0
            model.bus.add(model.t[i, k] <= model_parameters["T"] * model.r[i, k])

    return model


def add_arcs_except_od_constraints(
    model, model_parameters, A_1, A_2, A_3, A_4, A_5, A_6, N, M, S, K, e_is_valid
):
    """
    Adds flow conservation constraints for different arc types in the bus routing network.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    A_1, A_2, A_3, A_4, A_5, A_6 : set
        Different types of arc sets in the network
    N : set
        Set of bus stops
    M : set
        Set of schools
    S : set
        Set of students
    K : set
        Set of buses
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with added arc flow constraints
    """
    # Flow conservation constraints for arcs A_2 and A_3 (stop-to-stop and stop-to-school)
    for a in A_2 + A_3:
        for k in K:
            # Flow balance: incoming flow + students picked up - outgoing flow <= M(1-x)
            model.bus.add(
                sum(
                    [
                        model.w[l, a[0], k]
                        for l in (N + M + ["o"])
                        if (l, a[0]) in A_1 + A_2 + A_5
                    ]
                )
                + sum(model.e[a[0], s, k] for s in S if (a[0], s) in e_is_valid)
                - model.w[a[0], a[1], k]
                <= model_parameters["C"] * (1 - model.x[a, k])
            )

            # Reverse flow balance constraint
            model.bus.add(
                -(
                    sum(
                        [
                            model.w[l, a[0], k]
                            for l in (N + M + ["o"])
                            if (l, a[0]) in A_1 + A_2 + A_5
                        ]
                    )
                    + sum(model.e[a[0], s, k] for s in S if (a[0], s) in e_is_valid)
                    - model.w[a[0], a[1], k]
                )
                <= model_parameters["C"] * (1 - model.x[a, k])
            )

    # Flow conservation constraints for arcs A_4, A_5, and A_6 (school-related arcs)
    for a in A_4 + A_5 + A_6:
        for k in K:
            # Flow balance: incoming flow + school load change - outgoing flow <= M(1-x)
            model.bus.add(
                sum([model.w[l, a[0], k] for l in (N + M) if (l, a[0]) in A_3 + A_4])
                - model.v[a[0], k]
                - model.w[a[0], a[1], k]
                <= model_parameters["C"] * (1 - model.x[a, k])
            )

            # Reverse flow balance constraint
            model.bus.add(
                -(
                    sum(
                        [model.w[l, a[0], k] for l in (N + M) if (l, a[0]) in A_3 + A_4]
                    )
                    - model.v[a[0], k]
                    - model.w[a[0], a[1], k]
                )
                <= model_parameters["C"] * (1 - model.x[a, k])
            )

    return model


def add_school_bus_student_index_constraint(
    model, model_parameters, N, M, S, K, G_ms, e_is_valid
):
    """
    Adds constraints linking school-student assignments with bus visits and student pickups.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    N : set
        Set of bus stops
    M : set
        Set of schools
    S : set
        Set of students
    K : set
        Set of buses
    G_ms : dict
        Parameter indicating school-student assignments
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with added school-bus-student index constraints
    """
    for m in M:
        for s in S:
            for k in K:
                valid_stops = [n for (n, student) in e_is_valid if student == s]

                # Constraint - Link school-student assignment with bus visits and student pickup (Equation 15)
                model.bus.add(
                    G_ms[(m, s)] + sum(model.e[i, s, k] for i in valid_stops)
                    <= model.r[m, k] + 1
                )

    return model


def add_link_travel_time_pick_up_constraint(
    model, model_parameters, S, K, A_2, A_3, delta_t_ij, e_is_valid
):
    """
    Adds travel time constraints for pickup operations between stops and to schools.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds (A_1, B_1, T)
    S : set
        Set of students
    K : set
        Set of buses
    A_2 : set
        Set of arcs from stops to stops
    A_3 : set
        Set of arcs from stops to schools
    delta_t_ij : dict
        Travel time between nodes i and j
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with added pickup travel time constraints
    """
    for a in A_2 + A_3:
        for k in K:
            # Constraint - Travel time with pickup service time (Equation 17)
            valid_students_at_i = [s for s in S if (a[0], s) in e_is_valid]
            model.bus.add(
                model.t[a[0], k]
                + model_parameters["A_1"]
                + model_parameters["B_1"]
                * sum(model.e[a[0], s, k] for s in valid_students_at_i)
                + delta_t_ij[(a[0], a[1])]
                - model.t[a[1], k]
                <= model_parameters["T"] * (1 - model.x[a, k])
            )

    return model


def add_link_travel_time_drop_off_constraint(
    model, model_parameters, A_4, A_5, A_6, K, delta_t_ij
):
    """
    Adds travel time constraints for drop-off operations at schools.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds (A_2, B_2, T)
    A_4 : set
        Set of arcs from schools to schools
    A_5 : set
        Set of arcs from schools to stops
    A_6 : set
        Set of arcs from schools to destination
    K : set
        Set of buses
    delta_t_ij : dict
        Travel time between nodes i and j

    Output
    ------
    model : ConcreteModel
        The updated model with added drop-off travel time constraints
    """
    for a in A_4 + A_5 + A_6:
        for k in K:
            # Constraint - Travel time with drop-off service time (Equation 18)
            model.bus.add(
                model.t[a[0], k]
                + model_parameters["A_2"]
                + model_parameters["B_2"] * model.v[a[0], k]
                + delta_t_ij[(a[0], a[1])]
                - model.t[a[1], k]
                <= model_parameters["T"] * (1 - model.x[a, k])
            )

    return model


def add_student_pick_up_time_constraint(model, N, S, K, model_parameters, e_is_valid):
    """
    Adds constraints to link student pickup times with bus arrival times at stops.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    N : set
        Set of bus stops
    S : set
        Set of students
    K : set
        Set of buses
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with added student pickup time constraints
    """
    for i in N:
        for s in S:
            for k in K:
                if (i, s) in e_is_valid:
                    # Constraint - Link pickup time variable with assignment variable (Equation 24)
                    model.bus.add(
                        model.tau[i, s, k] <= model_parameters["T"] * model.e[i, s, k]
                    )

                    # Constraint - Pickup time cannot exceed bus arrival time (Equation 25)
                    model.bus.add(model.tau[i, s, k] <= model.t[i, k])

                    # Constraint - Pickup time equals bus arrival time when student is picked up
                    model.bus.add(
                        model.tau[i, s, k]
                        >= model.t[i, k]
                        - model_parameters["T"] * (1 - model.e[i, s, k])
                    )

                    # Constraint - Link pickup time with student's overall pickup time
                    model.bus.add(
                        model.tau[i, s, k]
                        + model_parameters["T"] * (1 - model.e[i, s, k])
                        >= model.p[s, k]
                    )

    return model


def add_student_drop_off_time_constraint(
    model, model_parameters, N, M, S, K, G_ms, e_is_valid, G_ms_valid
):
    """
    Adds constraints to link student drop-off times with bus arrival times at schools.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    N : set
        Set of bus stops
    M : set
        Set of schools
    S : set
        Set of students
    K : set
        Set of buses
    G_ms : dict
        Parameter indicating school-student assignments
    e_is_valid : set
        Set of valid combinations of stops and students
    G_ms_valid : set
        Set of valid combinations of schools and students

    Output
    ------
    model : ConcreteModel
        The updated model with added student drop-off time constraints
    """
    for m in M:
        for s in S:
            for k in K:
                valid_stops = [n for (n, student) in e_is_valid if student == s]
                if (m, s) in G_ms_valid:
                    # Constraint - Drop-off time cannot exceed bus arrival time at school (Equation 28)
                    model.bus.add(model.kappa[m, s, k] <= model.t[m, k])

                    # Constraint - Drop-off time equals bus arrival time when student is on bus (Equation 29)
                    model.bus.add(
                        model.kappa[m, s, k]
                        >= model.t[m, k]
                        - model_parameters["T"]
                        * (1 - sum(model.e[i, s, k] for i in valid_stops))
                    )

                    # Constraint - Link drop-off time variable with student assignment (Equation 27)
                    model.bus.add(
                        model.kappa[m, s, k]
                        <= model_parameters["T"]
                        * sum(model.e[i, s, k] for i in valid_stops)
                    )

                    # Constraint - Link drop-off time with student's overall drop-off time (Equation 21)
                    model.bus.add(model.kappa[m, s, k] <= model.d[s, k])

    return model


def no_additional_pick_up_after_drop_off_constraint(
    model, model_parameters, M, N, K, S, D_ms, e_is_valid
):
    """
    Adds constraints to ensure buses don't pick up additional students after dropping off at schools.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    M : set
        Set of schools
    N : set
        Set of bus stops
    K : set
        Set of buses
    S : set
        Set of students
    D_ms : dict
        Parameter indicating school-student assignments
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with constraints preventing pickup after drop-off
    """
    for m in M:
        for i in N:
            for k in K:
                valid_students = [s for (n, s) in e_is_valid if n == i]
                for s in valid_students:
                    # Constraint - Ensure school visit happens after student pickup (no pickup after drop-off) (Equation 30)
                    model.bus.add(
                        model_parameters["big_M"]
                        * (D_ms[(m, s)] + model.e[i, s, k] - 2)
                        <= model.t[m, k] - model.t[i, k]
                    )

    return model


def add_student_schoolbus_constraint(model, N, S, K, model_parameters, e_is_valid):
    """
    Adds constraints to link student pickup and drop-off times with bus assignments.

    Params
    ------
    model : ConcreteModel
        The Pyomo model instance
    N : set
        Set of bus stops
    S : set
        Set of students
    K : set
        Set of buses
    model_parameters : dict
        Dictionary containing model parameters and constant bounds
    e_is_valid : set
        Set of valid combinations of stops and students

    Output
    ------
    model : ConcreteModel
        The updated model with added student-schoolbus constraints
    """
    for s in S:
        for k in K:
            valid_stops = [n for (n, student) in e_is_valid if student == s]

            # Constraint - Drop-off time is bounded by bus assignment (Equation 22)
            model.bus.add(
                model_parameters["T"] * sum([model.e[i, s, k] for i in valid_stops])
                >= model.d[s, k]
            )

            # Constraint - Pickup time is bounded by bus assignment (Equation 23)
            model.bus.add(
                model_parameters["T"] * sum([model.e[i, s, k] for i in valid_stops])
                >= model.p[s, k]
            )

            # Constraint - Calculate travel time delta (drop-off time minus pickup time)
            model.bus.add(model.t_delta[s, k] >= model.d[s, k] - model.p[s, k])
            model.bus.add(model.t_delta[s, k] <= model.d[s, k] - model.p[s, k])

    return model


def run_SBRSP_instance_full_model(
    model, storage_location=None, log_file_name="solve_log.txt", model_name="model.pkl"
):
    """
    Solve a given Pyomo model using Gurobi solver, save solver logs and the model instance.

    Parameters:
    -----------
    model : Pyomo ConcreteModel
        The Pyomo model instance to be solved.
    storage_location : str or None, optional
        Path to the folder where results will be saved. Defaults to one folder up,
        then into 'results/toy_results'. The folder will be created if it does not exist.
    log_file_name : str, optional
        Name of the log file. Must have a '.txt' extension. Default is 'solve_log.txt'.
    model_name : str, optional
        Name of the file to save the model instance. Must have a '.pkl' extension.
        Default is 'model.pkl'.

    Returns:
    --------
    model : Pyomo ConcreteModel
        The solved Pyomo model instance.
    """
    if storage_location is None:
        # Go one folder up, then into 'results/toy_results'
        storage_location = os.path.join("..", "results", "toy_results")
    # Ensure the directory exists
    os.makedirs(storage_location, exist_ok=True)
    # Check and correct extensions
    if not log_file_name.endswith(".txt"):
        log_file_name += ".txt"
    if not model_name.endswith(".pkl"):
        model_name += ".pkl"
    # Absolute paths for saving files
    log_path = os.path.join(storage_location, log_file_name)
    model_path = os.path.join(storage_location, model_name)
    print("##### Solve the model #####")
    solver = SolverFactory("gurobi")
    # Uncomment below if you want to use these options:
    # solver.options["mipgap"] = 0.01
    # solver.options['TimeLimit'] = 10000

    # Solve model and redirect output
    results = solver.solve(model, keepfiles=True, tee=True, logfile=log_path)

    print(results.solver)

    # Check infeasibility
    if results.solver.termination_condition == TerminationCondition.infeasible:
        print(
            "\nModel is infeasible. Attempting to find IIS (Irreducible Inconsistent Subsystem)..."
        )

        # Extract Gurobi model from Pyomo solver interface
        gurobi_solver = solver._solver_model

        # Request IIS
        gurobi_solver.computeIIS()

        # Save IIS to a file (optional)
        iis_file = os.path.join(storage_location, "model_iis.ilp")
        gurobi_solver.write(iis_file)
        print(f"IIS written to {iis_file}")

        print("\nConstraints involved in IIS:")
        # Constraints that are marked as IIS members are accessible via gurobi_solver.getAttr("IISConstr")
        iis_constr_indicators = gurobi_solver.getAttr("IISConstr")

        # Map Gurobi constraints back to Pyomo constraints:
        # Pyomo constraints are stored internally differently, but if you named your Pyomo constraints,
        # you can attempt to match by order or name.
        # A robust way is to iterate over Pyomo constraints you want to check and print those corresponding.

        # Pyomo constraints in gurobi_solver:
        gurobi_constrs = gurobi_solver.getConstrs()

        for idx, constr in enumerate(gurobi_constrs):
            if iis_constr_indicators[idx] == 1:
                # Try to find Pyomo constraint name somehow:
                # Unfortunately, direct mapping might be hard, but if Pyomo constraints have names,
                # and if you built the model with consistent order, they might correspond.
                print(f"  Gurobi constraint #{idx}: {constr.ConstrName}")

        print("\nAlternatively, review the IIS file for detailed info.")

    # Save the model instance
    with open(model_path, mode="wb") as file:
        cloudpickle.dump(model, file)

    return model
