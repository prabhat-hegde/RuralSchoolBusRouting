import sys
import warnings

warnings.filterwarnings("ignore")

sys.path.insert(0, "../src")  # Adjust the path to import from the src directory
from rsbrsp_full_model import *
from toy_model_plotting_functions import *
import pandas as pd
import json


schools_considered = [
    "Richmond Middle School, Hanover, NH, USA",
    "Hanover High School, Hanover, NH, USA",
]
nodes = pd.read_csv("../data/bus_stops_oct2018.csv")
distances_df = pd.read_csv("../data/Coordinates_distancematrix.csv")
with open("../data/final_assignments_1.json") as f:
    final_assignments = json.load(f)
final_assignments = {}
final_assignments["91 Lyme Road, Hanover, NH, USA"] = [2, 2]
# final_assignments['194 Lyme Road, Hanover, NH, USA'] = [2,2]
final_assignments["29 Lyme Road, Hanover, NH, USA"] = [2, 2]
final_assignments["1 Mourlyn Road, Hanover, NH, USA"] = [2, 2]
# final_assignments['greensboro @ hollenbeck, Hanover, NH, USA'] = [2,2]
# final_assignments['11 Lyme Road, Hanover, NH, USA'] = [2,2]
# final_assignments['North Park Street, Hanover, NH, USA'] = [2,2]
# final_assignments['Dorrance Pl & South Main Street, Hanover, NH, USA'] = [2,2]
final_assignments["119 Lyme Road, Hanover, NH, USA"] = [2, 2]
#
students, stops_considered = process_initial_student_assignments(
    final_assignments, schools_considered
)
print(distances_df.head())
model_sets, model_parameters = setup_optimization_sets(
    students, stops_considered, schools_considered, distances_df
)
m, all_stops = create_map_visualization(nodes, stops_considered, schools_considered)
model = generate_SBRSP_instance(model_sets, model_parameters)
solved_model = run_SBRSP_instance_full_model(
    model,
    storage_location="../results/toy_results",
    log_file_name="logfile_base.txt",
    model_name="model_base.pkl",
)
