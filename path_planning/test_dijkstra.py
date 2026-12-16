
from dijkstra import dijkstra


graph = {
    "A": {"B": 4, "C": 2},
    "B": {"A": 4, "C": 1, "D": 5},
    "C": {"A": 2, "B": 1, "D": 8},
    "D": {"B": 5, "C": 8}
}


path, cost, explored = dijkstra(
    graph,
    start="A",
    goal="D"
)


print("===== DIJKSTRA RESULT =====")

print("Shortest path:", path)

print("Total cost:", cost)

print("Exploration order:", explored)

print("Explored nodes:", len(explored))


# Verify results
assert path == ["A", "C", "B", "D"]

assert cost == 8

assert explored == ["A", "C", "B", "D"]


# Test unreachable destination
disconnected_graph = {
    "A": {"B": 2},
    "B": {"A": 2},
    "C": {}
}

path, cost, explored = dijkstra(
    disconnected_graph,
    "A",
    "C"
)

assert path == []

assert cost == float("inf")


# Test start equals goal
path, cost, explored = dijkstra(
    graph,
    "A",
    "A"
)

assert path == ["A"]

assert cost == 0

print("All assertions passed.")
