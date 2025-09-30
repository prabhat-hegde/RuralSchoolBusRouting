# Hegde_Vaze_2025

## Rural Schol Bus Routing and Scheduling


Prabhat Hegde <sup> 1 *</sup> and Vikrant Vaze <sup>1</sup>

<sup>1</sup> Thayer School of Engineering, Dartmouth College; Hanover, 03755, USA.

<sup>*</sup> corresponding author : Prabhat.Hegde.TH@dartmouth.edu

## Abstract

Long school bus rides adversely affect student performance and well-being. Rural school bus rides are particularly long, incentivizing parents to drive their children to school rather than to opt for the school bus. This in turn exacerbates the traffic congestion around schools, further compounding the problem of long bus rides, creating a vicious cycle. It also results in underutilized school buses and higher bus operating costs per rider. To address these challenges, this paper focuses on the design of rural school bus routes and schedules, a particularly challenging problem due to its unique operational complexities, including mixed loading and irregular road networks. We formalize a rural school bus routing and scheduling model that tackles these complexities while minimizing the total bus ride time of students. We develop an original road network-aware cluster-then-route heuristic that leverages our problem formulation to produce high-quality solutions and demonstrate its superior performance through extensive ablation studies. For real-world case studies, our approach outperforms status quo solutions by reducing the bus ride times of students by 37-39%. Our solutions also make the school bus more attractive, helping address both the underutilization of school buses and the prevalence of private commutes. Our routing and scheduling approach can improve school bus use by 17-19% and reduce car trips that induce congestion near schools by 12-17%. Many rural school districts share the operational characteristics modeled in this study, including long bus rides, high operational expenditures, mixed loading, and a high proportion of car-based school commutes, suggesting the broad applicability of our approach. Ultimately, by reducing student travel times, increasing school bus utilization, and alleviating congestion near schools, our approach enables rural school district planners to address transportation-related barriers to student performance and well-being. 

## Overview of this repository
This repository includes the code and instructions for replicating the main analysis in the paper <u>*Rural School Bus Routing and Scheduling.*</u>





## Reproduce our experiment
You can follow the instructions below to replicate all results reported in the manuscript and supplementary materials. NOTE : Because we cannot share the actual locations of the students, we instead provide a synthetic dataset on which our method can be applied.  Replication does not imply reproducibility.

To reproduce:
1. Clone this repository into a local directory.
2. Get your environment ready. We recommend using `mamba`.
   
    a) Change directory to env with `cd env`.
   
    b) Run mamba `env create -f env.yml` or replace `mamba` with `conda`.
   
    c) Once this is complete, run `mamba activate rsbrsp_test`.
   
    d) Change to the main directory using `cd ..`.
   
    e) Change to the workflow directory with `cd workflow`.
   




Please contact [Prabhat.Hegde.TH@dartmouth.edu](mailto:Prabhat.Hegde.TH@dartmouth.edu) if you have any problems following these instructions. If you are a rural school district and would like to use our paper to redesign your routes, please contact [Prabhat.Hegde.TH@dartmouth.edu](mailto:Prabhat.Hegde.TH@dartmouth.edu)


