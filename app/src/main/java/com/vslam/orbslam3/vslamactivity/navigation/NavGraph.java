package com.vslam.orbslam3.vslamactivity.navigation;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;

/**
 * Weighted graph for indoor routing.
 * This version uses real Dijkstra: priority = distance from start only.
 */
public class NavGraph {
    private final Map<String, NavNode> nodes = new HashMap<>();
    private final Map<String, List<String>> edges = new HashMap<>();

    public void addNode(NavNode node) {
        nodes.put(node.id, node);
        edges.putIfAbsent(node.id, new ArrayList<>());
    }

    public void connect(String idA, String idB) {
        if (!nodes.containsKey(idA) || !nodes.containsKey(idB)) {
            throw new IllegalArgumentException("Cannot connect missing node: " + idA + " <-> " + idB);
        }
        edges.get(idA).add(idB);
        edges.get(idB).add(idA);
    }

    public NavNode getNode(String id) {
        return nodes.get(id);
    }

    public boolean containsNode(String id) {
        return nodes.containsKey(id);
    }

    private double distance(NavNode a, NavNode b) {
        double dx = a.x - b.x;
        double dy = a.y - b.y;
        return Math.sqrt(dx * dx + dy * dy);
    }

    public List<NavNode> findPath(String startId, String goalId) {
        List<NavNode> empty = new ArrayList<>();
        if (!nodes.containsKey(startId) || !nodes.containsKey(goalId)) {
            return empty;
        }

        Map<String, Double> dist = new HashMap<>();
        Map<String, String> cameFrom = new HashMap<>();
        Set<String> visited = new HashSet<>();

        PriorityQueue<String> open = new PriorityQueue<>(
                Comparator.comparingDouble(id -> dist.getOrDefault(id, Double.MAX_VALUE))
        );

        dist.put(startId, 0.0);
        open.add(startId);

        while (!open.isEmpty()) {
            String current = open.poll();
            if (!visited.add(current)) continue;
            if (current.equals(goalId)) break;

            for (String neighbor : edges.getOrDefault(current, new ArrayList<>())) {
                if (visited.contains(neighbor)) continue;

                double newDistance = dist.get(current) + distance(nodes.get(current), nodes.get(neighbor));
                if (newDistance < dist.getOrDefault(neighbor, Double.MAX_VALUE)) {
                    dist.put(neighbor, newDistance);
                    cameFrom.put(neighbor, current);
                    open.add(neighbor);
                }
            }
        }

        if (!startId.equals(goalId) && !cameFrom.containsKey(goalId)) {
            return empty;
        }

        List<NavNode> path = new ArrayList<>();
        String current = goalId;
        while (current != null) {
            NavNode node = nodes.get(current);
            if (node == null) return empty;
            path.add(0, node);
            current = cameFrom.get(current);
        }
        return path;
    }
}
