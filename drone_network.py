from collections import defaultdict, deque
import json
import heapq
import os   

class Node:
    def __init__(self, node_id, node_type, name="", x=0, y=0):
        self.id = node_id        # String, e.g., "HUB"
        self.type = node_type    # String, e.g., "distributor"
        self.name = name
        self.x = x
        self.y = y

    # This is like Java's toString() - it helps us print the object nicely
    def __repr__(self):
        return f"Node({self.id}, {self.type})"
    
class Edge:
    def __init__(self, from_node, to_node, energy, capacity, bidirectional=False):
        self.from_node = from_node  # String (ID of start node)
        self.to_node = to_node      # String (ID of end node)
        self.energy = energy        # Integer (Cost)
        self.capacity = capacity    # Integer (Max drones)
        self.bidirectional = bidirectional # Boolean
        self.active = True          #<-- Default is "Open for Flying" -->(for B2)

    def __repr__(self):
        # Let's verify if it's closed in the print output
        status = "" if self.active else " [BLOCKED]"
        return f"Edge({self.from_node} -> {self.to_node}, cost={self.energy}){status}"
    

# To detect "loops" efficiently, we use a small helper structure called Union-Find. It keeps track of which nodes are already connected to each other.(requirement F6)
class UnionFind:
    def __init__(self, nodes):
        # Initially, every node is its own parent (its own isolated group)
        self.parent = {node_id: node_id for node_id in nodes}

    def find(self, item):
        # Recursively find the representative (root) of the group
        if self.parent[item] == item:
            return item
        return self.find(self.parent[item])

    def union(self, set_a, set_b):
        # Merge two groups together
        root_a = self.find(set_a)
        root_b = self.find(set_b)
        if root_a != root_b:
            self.parent[root_a] = root_b
            return True # Successfully merged
        return False # They were already in the same group (this would form a cycle)

class Graph:
    def __init__(self):
        self.nodes = {}  # Dictionary: maps ID -> Node object
        self.edges = {}  # Dictionary: maps Node ID -> List of Edge objects

    def add_node(self, node):
        self.nodes[node.id] = node
        # Initialize an empty list of edges for this node if it doesn't exist
        if node.id not in self.edges:
            self.edges[node.id] = []

    def add_edge(self, edge):
        # Add the forward edge
        if edge.from_node in self.edges:
            self.edges[edge.from_node].append(edge)

        
        # If it's bidirectional, we essentially add a reverse edge automatically
        if edge.bidirectional:
            # Create a reverse edge swapping 'to' and 'from'
            reverse_edge = Edge(edge.to_node, edge.from_node, edge.energy, edge.capacity, True)
            reverse_edge.active = edge.active #keep status for both directions
            if edge.to_node in self.edges:
                self.edges[edge.to_node].append(reverse_edge)

    # --- F2: FIND EFFICIENT ROUTE (Dijkstra) ---
    def find_shortest_path(self, start_id, end_id):
        """
        Calculates the path with the lowest energy consumption using Dijkstra's Algorithm.
        Returns: (total_energy, path_list)
        """

        # 1. SAFETY CHECK: Do these nodes actually exist?
        if start_id not in self.nodes or end_id not in self.nodes:
            print(f"Error: One or both nodes ('{start_id}', '{end_id}') do not exist in the network.")
            return None, []
        

        # Priority Queue stores tuples: (current_energy_cost, current_node_id)
        # We start at start_id with 0 energy cost.
        pq = [(0, start_id)]
        
        # Dictionary to store the cheapest known cost to reach each node
        min_energy = {node_id: float('inf') for node_id in self.nodes}
        min_energy[start_id] = 0
        
        # Dictionary to store "where we came from" to reconstruct the path later
        previous_node = {node_id: None for node_id in self.nodes}
        
        visited = set()

        while pq:
            # Pop the node with the lowest energy cost so far
            current_cost, current_id = heapq.heappop(pq)
            
            # If we reached the destination, we are done!
            if current_id == end_id:
                break
            
            if current_id in visited:
                continue
            visited.add(current_id)
            
            # Check neighbors
            if current_id in self.edges:
                for edge in self.edges[current_id]:
                    if not edge.active:
                        continue # Skip this edge if it is a no-fly zone
                    neighbor = edge.to_node
                    new_cost = current_cost + edge.energy
                    
                    # If we found a cheaper way to get to the neighbor, update it
                    if new_cost < min_energy[neighbor]:
                        min_energy[neighbor] = new_cost
                        previous_node[neighbor] = current_id
                        heapq.heappush(pq, (new_cost, neighbor))
        
        # --- Reconstruct the Path ---
        # If the end_id is still infinity, we never reached it
        if min_energy[end_id] == float('inf'):
            print(f"No path found from {start_id} to {end_id}")
            return None, []
        
        # Backtrack from end to start to build the path list
        path = []
        curr = end_id
        while curr is not None:
            path.insert(0, curr) # Add to front of list
            curr = previous_node[curr]
            
        print(f"Shortest path from {start_id} to {end_id}: {path} (Energy: {min_energy[end_id]})")
        return min_energy[end_id], path
    
    # --- B2: DEFINE NO-FLY ZONES ---
    def set_no_fly_zone(self, u, v, active_status=False):
        """
        Disables (or enables) the edge between u and v.
        If the edge is bidirectional, it disables the reverse direction too.
        """
        found = False
        
        # Check edges starting from u
        if u in self.edges:
            for edge in self.edges[u]:
                if edge.to_node == v:
                    edge.active = active_status
                    found = True
                    print(f"Flight corridor {u} -> {v} is now {'OPEN' if active_status else 'CLOSED'}.")
        
        # If we didn't find it directly, check if it was a reverse edge (v -> u)
        if v in self.edges:
             for edge in self.edges[v]:
                if edge.to_node == u:
                    edge.active = active_status
                    found = True
                    # We don't print here to avoid double printing
                    
        if not found:
            print(f"Error: No corridor found between {u} and {v}.")

    # --- F6: COMMUNICATION INFRASTRUCTURE (Kruskal's MST) ---
    def calculate_communication_network(self):
        """
        Calculates the Minimum Spanning Tree (MST) to connect all nodes
        with minimum total cost.
        """
        # 1) Keep the minimum-cost ACTIVE edge per undirected pair (u, v)
        best_edge_for_pair = {}  # (min_node, max_node) -> Edge

        for u in self.edges:
            for edge in self.edges[u]:
                if not edge.active:
                    continue
                a, b = sorted((edge.from_node, edge.to_node))
                pair = (a, b)
                if pair not in best_edge_for_pair or edge.energy < best_edge_for_pair[pair].energy:
                    best_edge_for_pair[pair] = edge

        unique_edges = list(best_edge_for_pair.values())

        # 2) Sort edges by cost (energy)
        sorted_edges = sorted(unique_edges, key=lambda e: e.energy)

        # 3) Apply Kruskal's Algorithm
        uf = UnionFind(self.nodes.keys())
        mst_edges = []
        total_cost = 0

        print(f"\nBuilding Communication Network (MST)...")
        for edge in sorted_edges:
            # If connecting these two nodes doesn't form a cycle...
            if uf.union(edge.from_node, edge.to_node):
                mst_edges.append(edge)
                total_cost += edge.energy
                print(f" - Adding link: {edge.from_node} <-> {edge.to_node} (Cost: {edge.energy})")
            else:
                print(f" - Skipping link: {edge.from_node} <-> {edge.to_node} (Creates Cycle)")

        print(f"Total Communication Network Cost: {total_cost}")
        return mst_edges
    
    # --- F4: CHECK RESILIENCE (Find Bridges) ---
    def find_critical_bridges(self):
        """
        Identifies 'Bridges' - active edges that, if removed, disconnect the graph.
        """
        timer = 0
        discovery_time = {node: -1 for node in self.nodes}
        low_link = {node: -1 for node in self.nodes}
        bridges = []
        
        # We need a recursive helper function for DFS
        def dfs(u, parent_id=None):
            nonlocal timer
            discovery_time[u] = timer
            low_link[u] = timer
            timer += 1
            
            for edge in self.edges.get(u, []):
                if not edge.active:
                    continue
                v = edge.to_node
                if v == parent_id:
                    continue
                    
                if discovery_time[v] != -1:
                        low_link[u] = min(low_link[u], discovery_time[v])
                else:
                    dfs(v, u)
                    low_link[u] = min(low_link[u], low_link[v])
                    if low_link[v] > discovery_time[u]:
                            bridges.append(tuple(sorted((u, v))))

        for start in self.nodes:
            if discovery_time[start] == -1:
                dfs(start)
        
        # Deduplicate
        bridges = sorted(set(bridges))

        print(f"\n--- Network Resilience Analysis ---")
        if not bridges:
            print("Status: ROBUST. No single link failure will split the network.")
        else:
            print(f"Status: VULNERABLE. Found {len(bridges)} critical bottlenecks:")
            for u, v in bridges:
                print(f"  [CRITICAL] Edge {u} <--> {v} is a BRIDGE.")
                
        return bridges
    

    # --- F3: CALCULATE DELIVERY CAPACITY (Max Flow) ---
    def calculate_max_flow(self, source, sink):
        """
        Calculates the maximum number of drones that can fly from source to sink
        simultaneously using the Edmonds-Karp algorithm.
        """
        return self.calculate_max_flow_to_area(source, [sink])
    
    def calculate_max_flow_to_area(self, source, sinks):
        if source not in self.nodes:
            print("Error: Source node not found.")
            return 0

        sinks = [s for s in sinks if s]
        if not sinks:
            print("Error: No sink nodes provided.")
            return 0

        missing = [s for s in sinks if s not in self.nodes]
        if missing:
            print(f"Error: Sink node(s) not found: {missing}")
            return 0

        # Build capacity map from ACTIVE edges only.
        # Use capacities[(u,v)] = total_capacity to support duplicates.
        capacities = defaultdict(int)
        for u in self.edges:
            for edge in self.edges[u]:
                if not edge.active:
                    continue
                capacities[(edge.from_node, edge.to_node)] += edge.capacity

        # Create a super-sink if multiple sinks
        super_sink = None
        if len(sinks) == 1:
            sink = sinks[0]
        else:
            super_sink = "__SUPER_SINK__"
            sink = super_sink
            # Big enough to not bottleneck (sum of incoming capacities is a safe upper bound)
            big = sum(cap for (u, v), cap in capacities.items() if v in sinks) or 10**9
            for s in sinks:
                capacities[(s, super_sink)] += big
        
        # Ensure reverse edges exist in the residual graph
        residual = defaultdict(int)
        for (u, v), cap in capacities.items():
            residual[(u, v)] += cap
            # make sure reverse key exists
            _ = residual[(v, u)]

        # Build adjacency from residual keys for efficient BFS
        adj = defaultdict(set)
        for (u, v) in list(residual.keys()):
            adj[u].add(v)
            adj[v].add(u)

        max_flow = 0

        # 2. Helper function: BFS to find a path with available capacity
        def bfs_find_path():
            parent = {node: None for node in self.nodes}
            if super_sink is not None:
                parent[super_sink] = None

            q = deque([source])
            parent[source] = source

            while q:
                u = q.popleft()
                if u == sink:
                    return parent

                for v in adj.get(u, []):
                    if v not in parent:
                        # for super_sink, parent dict already has it if present
                        parent[v] = None
                    if parent.get(v) is None and v != source and residual[(u, v)] > 0:
                        parent[v] = u
                        q.append(v)

            return None

        while True:
            parent = bfs_find_path()
            if not parent or parent.get(sink) is None:
                break

            # Find bottleneck
            path_flow = float('inf')
            v = sink
            while v != source:
                u = parent[v]
                path_flow = min(path_flow, residual[(u, v)])
                v = u

            # Update residual
            v = sink
            while v != source:
                u = parent[v]
                residual[(u, v)] -= path_flow
                residual[(v, u)] += path_flow
                adj[u].add(v)
                adj[v].add(u)
                v = u

            max_flow += path_flow

        if super_sink is None:
            print(f"Max Delivery Capacity from {source} to {sinks[0]}: {max_flow} drones/hour")
        else:
            print(f"Max Delivery Capacity from {source} to area({len(sinks)} points): {max_flow} drones/hour")
        return max_flow



    # --- NEW FUNCTION BELOW (To load JSON file) ---
    def load_from_json(self, filename):
        with open(filename, 'r') as f:
            data = json.load(f)

        # 1. Parse Nodes
        for node_data in data["nodes"]:
            # Create a Node object from the JSON data
            new_node = Node(
                node_data["id"],
                node_data["type"],
                node_data.get("name", ""), # Default to empty string if missing
                node_data.get("x", 0),     # Default to 0 if missing
                node_data.get("y", 0)
                )
            self.add_node(new_node)
        # 2. Parse Edges
        for edge_data in data["edges"]:
            # Map JSON keys to our internal Edge class
            # "energy_cost" in JSON -> energy in Class
            
            # Check if key is 'energy' or 'energy_cost' to support both formats
            cost = edge_data.get("energy_cost", edge_data.get("energy", 1))
            
            is_restricted = edge_data.get("restricted", False)
            
            new_edge = Edge(
                edge_data["from"],
                edge_data["to"],
                cost,
                edge_data["capacity"],
                edge_data["bidirectional"]
            )
            
            # If the JSON says it is restricted, set active to False
            if is_restricted:
                new_edge.active = False
                
            self.add_edge(new_edge)
        
        print(f"Successfully loaded {len(data['nodes'])} nodes and {len(data['edges'])} edges definition.")


    # --- F1: CHECK REACHABILITY ---
    def get_reachable_nodes(self, start_node_id):
        """
        Returns a set of all node IDs reachable from start_node_id
        using Breadth-First Search (BFS).
        """
        if start_node_id not in self.nodes:
            return set()

        visited = set()         # Keep track of visited nodes to avoid loops
        queue = [start_node_id] # A list acting as a queue (First-In-First-Out)
        visited.add(start_node_id)

        while queue:
            current_id = queue.pop(0) # Get the first element
            
            # Look at all outgoing edges from this node
            for edge in self.edges.get(current_id, []):
                    if not edge.active:
                        continue
                    neighbor = edge.to_node
                    
                    # If we haven't visited this neighbor yet...
                    if neighbor not in visited:
                        visited.add(neighbor)
                        queue.append(neighbor)
                
                        
        return visited

    def check_delivery_reachability(self, hub_id):
        """
        Checks if ALL 'delivery' type nodes are reachable from the hub.
        """
        # 1. Find all nodes that are supposed to be delivery points
        delivery_nodes = [n_id for n_id, node in self.nodes.items() if node.type == "delivery"]
        
        # 2. Find all nodes we can actually reach
        reachable_nodes = self.get_reachable_nodes(hub_id)
        
        # 3. Check if every delivery node is in the reachable set
        unreachable = []
        for target in delivery_nodes:
            if target not in reachable_nodes:
                unreachable.append(target)
                
        if not unreachable:
            print(f"Success: All {len(delivery_nodes)} delivery points are reachable from {hub_id}.")
            return True
        else:
            print(f"Warning: The following delivery points are NOT reachable from {hub_id}: {unreachable}")
    
        return False

    # --- B1 (Optional): CONSOLE VISUALIZATION ---
    def visualize_network(self):
        """Print a simple adjacency-list visualization.
            it shows all outgoing corridors per node and marks corridors as OPEN/BLOCKED.
        """
        print("\n=== DRONE NETWORK VISUALIZATION (Adjacency List) ===")
        for node_id in sorted(self.nodes.keys()):
            outgoing = self.edges.get(node_id, [])
            if not outgoing:
                print(f"{node_id} -> (no outgoing corridors)")
                continue

            parts = []
            for edge in outgoing:
                status = "BLOCKED" if not edge.active else "OPEN"
                parts.append(
                    f"{edge.to_node} (energy={edge.energy}, cap={edge.capacity}, {status})"
                )

            print(f"{node_id} -> " + " | ".join(parts))
#To clear the screen
def clear_screen():
    # Windows uses 'cls'
    try:
        os.system('cls' if os.name == 'nt' else 'clear')
    except:
        pass # If it fails, just ignore it     

# --- INTERACTIVE MENU ---
def main():
    g = Graph()
    # Calculate file path
    script_dir = os.path.dirname(os.path.abspath(__file__))
    file_path = os.path.join(script_dir, "data.json")

    try:
        g.load_from_json(file_path)
        data_loaded = True
    except FileNotFoundError:
        data_loaded = False

    while True:
        clear_screen() # To clear the screen
        print("\n" + "="*40)
        print("   NOVA SCHILDA DRONE PLANNER v1.1")
        print("="*40)
        
        if not data_loaded:
            print("(!) WARNING: 'data.json' not found.")
        else:
            print(f"Network Status: {len(g.nodes)} Nodes | {sum(len(e) for e in g.edges.values())} Edges")
        
        print("\n--- CORE FUNCTIONS ---")
        print("1. [F1] Check Reachability")
        print("2. [F2] Find Efficient Route(Dijkstra)")
        print("3. [F3] Check Delivery Capacity")
        print("4. [F4] Resilience Analysis")
        print("5. [F6] Build Comm Network")
        print("6. [B2] Manage No-Fly Zones")
        print("7. [B3] Add New Flight Corridor")
        print("8. Show All Nodes & Edges")
        print("9. Visualize network")
        print("0. Exit")
        print("="*40)

        choice = input("Select an option (0-9): ").strip()
        

        print("-" * 40)

        if choice == "1":
            hub = input("Enter Hub ID (default 'HUB'): ").strip().upper() or "HUB"
            g.check_delivery_reachability(hub)

        elif choice == "2":
            start = input("Start Node ID (e.g HUB): ").strip().upper()
            end = input("End Node ID (eg. D10): ").strip().upper()
            g.find_shortest_path(start, end)

        elif choice == "3":
            start = input("Source Node ID (e.g., HUB): ").strip().upper()
            end_raw = input("Sink Node ID(s) (e.g., D5): ").strip().upper()
            sinks = [s.strip() for s in end_raw.split(',') if s.strip()]
            if len(sinks) == 1:
                g.calculate_max_flow(start, sinks[0])
            else:
                g.calculate_max_flow_to_area(start, sinks)

        elif choice == "4":
            g.find_critical_bridges()

        elif choice == "5":
            g.calculate_communication_network()

        elif choice == "6":
            u = input("From Node (eg HUB): ").strip().upper()
            v = input("To Node (eg D19): ").strip().upper()
            action = input("Block or Open? (b/o): ").strip().lower()
            status = True if action == 'o' else False
            g.set_no_fly_zone(u, v, status)

        elif choice == "7":
            u = input("From Node (eg. HUB): ").strip().upper()
            v = input("To Node (eg. D14): ").strip().upper()
            try:
                energy = int(input("Energy Cost: "))
                capacity = int(input("Capacity: "))
                bidir = True if input("Bidirectional? (y/n): ").lower() == 'y' else False
                
                if u not in g.nodes: g.add_node(Node(u, "new_loc"))
                if v not in g.nodes: g.add_node(Node(v, "new_loc"))

                new_edge = Edge(u, v, energy, capacity, bidir)
                g.add_edge(new_edge)
                print(f"Added: {new_edge}")
            except ValueError:
                print("Invalid number input.")

        elif choice == "8":
            node_list = sorted(list(g.nodes.keys()))
            for i in range(0, len(node_list), 10):
                print(", ".join(node_list[i:i+10]))
            print(f"\nTotal Edges: {sum(len(edges) for edges in g.edges.values())}")

        elif choice == "9":
            g.visualize_network()
            
        elif choice == "0":
            print("Exiting...")
            break
        
        else:
            print("Invalid selection. Please try again.")

        input("\nPress Enter to return to menu...")

if __name__ == "__main__":
    main()
