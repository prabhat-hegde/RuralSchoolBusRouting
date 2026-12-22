# Hegde & Vaze 2026 | Transportation Science

## Rural School Bus Routing and Scheduling

Prabhat Hegde<sup>1,*</sup> and Vikrant Vaze<sup>1</sup>

<sup>1</sup> Thayer School of Engineering, Dartmouth College, Hanover, NH 03755, USA

<sup>*</sup> Corresponding author: [Prabhat.Hegde@princeton.edu](mailto:Prabhat.Hegde@princeton.edu)

## Abstract

Long school bus rides adversely affect student performance and well-being. Rural school bus rides are particularly long, incentivizing parents to drive their children to school rather than to opt for the school bus. This in turn exacerbates the traffic congestion around schools, further compounding the problem of long bus rides, creating a vicious cycle. It also results in underutilized school buses and higher bus operating costs per rider. To address these challenges, this paper focuses on the design of rural school bus routes and schedules, a particularly challenging problem due to its unique operational complexities, including mixed loading and irregular road networks. We formalize a rural school bus routing and scheduling model that tackles these complexities while minimizing the total commute time of students. We develop an original road network-aware cluster-then-route heuristic that leverages our problem formulation to produce high-quality solutions. For real-world case studies, our approach outperforms status quo solutions by reducing the commute times of students by 22–25%. Our solutions also make the school bus more attractive, helping address both the underutilization of school buses and the prevalence of car commutes. Our routing and scheduling approach can improve school bus use by 14–15% and reduce car trips that induce congestion near schools by 10–13%. Many rural school districts share the operational characteristics modeled in this study, including long bus rides, high operational expenditures, mixed loading, and a high proportion of car-based school commutes, suggesting the broad applicability of our approach. Ultimately, by reducing student travel times, increasing school bus utilization, and alleviating congestion near schools, our approach enables rural school district planners to address transportation-related barriers to student performance and well-being.

## For school districts

If you are a rural school district interested in redesigning your bus routes with this approach, please get in touch. We can work with your data directly, so no technical setup is needed on your end.

Contact: [Prabhat.Hegde@princeton.edu](mailto:Prabhat.Hegde@princeton.edu)

## Overview of this repository

This repository contains a toy example of the mixed-integer optimization model formulated in the paper *Rural School Bus Routing and Scheduling*, so that researchers can explore and build on the formulation.

Because we cannot share the actual locations of students, in compliance with the [Family Educational Rights and Privacy Act (FERPA)](https://studentprivacy.ed.gov/ferpa), the example uses synthetic data. Replication does not imply reproducibility.

## Getting started

1. Clone this repository into a local directory.
2. Set up the environment (we recommend `mamba`; `conda` also works):
   ```bash
   cd env
   mamba env create -f env.yml
   mamba activate schoolbusrouting
   cd ../workflow
   ```
3. Run the toy example to explore the published model formulation:
   ```bash
   jupyter notebook rsbrsp_model_scaling_toy_example_published.ipynb
   ```
   You can add more stops and students to see how the model scales, provided the corresponding travel times are supplied. The original implementation prior to peer review is also retained in this repository.

The model is solved with [Gurobi](https://www.gurobi.com) 11.0.3, which requires a license. Licenses are [free for academic use](https://www.gurobi.com/academia/academic-program-and-licenses/).

To visualize bus routes on the road network, obtain a free API key from [openrouteservice](https://account.heigit.org/) and replace `YOUR_OPENROUTESERVICE_API_KEY` in `src/toy_model_plotting_functions.py`. An API key is not required to solve the optimization model.

If you have any problems following these instructions, please contact [Prabhat.Hegde@princeton.edu](mailto:Prabhat.Hegde@princeton.edu).

> [!NOTE]
> The files `logfile_base.txt` and `model_base.pkl` in `results/toy_results/`
> correspond to the original formulation prior to peer review.
> Running the notebook for the published formulation generates
> `logfile_published.txt` and `model_published.pkl`, respectively.

## Citation

If you use our model formulation or build on it, please cite:

```bibtex
@article{hegde2026rural,
  title   = {Rural School Bus Routing and Scheduling},
  author  = {Hegde, Prabhat and Vaze, Vikrant},
  journal = {Transportation Science},
  year    = {2026},
  doi     = {10.1287/trsc.2025.0293}
}
```
<!--
> [!NOTE]
> The model formulation in this repository is an earlier version of the model before the paper went through peer review. It will be updated to the published version soon.
-->
## License

This project is licensed under the [GNU General Public License v3.0](LICENSE).
