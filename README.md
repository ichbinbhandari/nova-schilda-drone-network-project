# Nova–Schilda Drone Network (Graph Algorithms Project)

This repository contains our implementation and report for the **Nova–Schilda Drone Network** project.
The system models a drone corridor network as a graph and provides functions **B1–B3** and **F1–F4, F6** via a CLI.

## Team Members
- Krishna Raj Bhandari
- Suraj Bhatta

## Repository Structure
- `drone_network.py` – Main Python program (CLI + algorithms)
- `data.json` – Input network (nodes + corridors)
- `Nova_Schilda_Drone_Network__Project_Report.pdf` – Final report (submission)

## Implemented Requirements (Overview)

### Basic Functions
- **B1 – Network initialization:** Load nodes and corridors from `data.json` and build the graph.
- **B2 – No-fly zones:** Mark corridors as restricted/unrestricted (restricted corridors are ignored by algorithms).
- **B3 – Expand network:** Add new locations and corridors through the CLI.

### Feature Functions
- **F1 – Reachability:** BFS to find reachable locations from a starting node.
- **F2 – Efficient route planning:** Dijkstra’s algorithm to find minimum-energy routes.
- **F3 – Delivery capacity:** Max-flow (Edmonds–Karp) for maximum delivery throughput to one or multiple sinks.
- **F4 – Network resilience:** Identify critical corridors affecting connectivity.
- **F6 – Communication network:** Minimum Spanning Tree (MST) for cost-efficient communication setup.

> Detailed input formats and examples are included in the report appendix.

## How to Run

### Prerequisites
- Python 3.9+ (standard library only)

### Run the Program
```bash
python drone_network.py
