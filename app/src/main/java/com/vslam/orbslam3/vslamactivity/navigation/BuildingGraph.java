package com.vslam.orbslam3.vslamactivity.navigation;

/**
 * Combined graph for the whole building (Floor 2 + Floor 3) so routes can cross
 * floors. Floors are joined ONLY at the stairs, which sit at the E nodes and are
 * independent per section: A2E<->A3E, B2E<->B3E, C2E<->C3E.
 *
 * Node coordinates are identical to each single-floor graph (the floors are
 * vertically stacked), so a stair edge has ~0 horizontal cost -- Dijkstra still
 * routes correctly because the floor is encoded in the node id (A2E vs A3E).
 */
public class BuildingGraph {

    public static NavGraph build() {
        NavGraph g = new NavGraph();
        addFloor(g, 2);
        addFloor(g, 3);

        // Vertical stairs (each section's own stairwell connects both floors).
        g.connect("A2E", "A3E");
        g.connect("B2E", "B3E");
        g.connect("C2E", "C3E");

        return g;
    }

    private static void addFloor(NavGraph g, int f) {
        String labA_N = (f == 2) ? "A220" : "A300 Auditorium";
        String labB_N = (f == 2) ? "B220 + B221" : "Cafeteria (Fabiola/Bites&Beats)";
        String labC_N = (f == 2) ? "C220 + C221" : "C320 + C321";
        String labA_W = (f == 2) ? "A Entrance (glass wall)" : "A Entrance";

        // Section A
        g.addNode(new NavNode("A" + f + "W", labA_W,                      -4, 0,  "entrance"));
        g.addNode(new NavNode("A" + f + "N", labA_N,                       0, 4,  "room"));
        g.addNode(new NavNode("A" + f + "S", "A" + f + "01-19 + Elevator", 0, -4, "room"));
        g.addNode(new NavNode("A" + f + "E", "A->B Transition + Stairs",   4, 0,  "junction"));

        // Section B
        g.addNode(new NavNode("B" + f + "W", "B->A Transition",            36, 0,  "junction"));
        g.addNode(new NavNode("B" + f + "N", labB_N,                       40, 4,  "room"));
        g.addNode(new NavNode("B" + f + "S", "B" + f + "01-19 + Elevator", 40, -4, "room"));
        g.addNode(new NavNode("B" + f + "E", "B->C Transition + Stairs",   44, 0,  "junction"));

        // Section C
        g.addNode(new NavNode("C" + f + "W", "C->B Transition",            76, 0,  "junction"));
        g.addNode(new NavNode("C" + f + "N", labC_N,                       80, 4,  "room"));
        g.addNode(new NavNode("C" + f + "S", "C" + f + "01-19 + Elevator", 80, -4, "room"));
        g.addNode(new NavNode("C" + f + "E", "C Entrance + Stairs",        84, 0,  "entrance"));

        // Internal perimeter loops
        g.connect("A" + f + "W", "A" + f + "N");
        g.connect("A" + f + "N", "A" + f + "E");
        g.connect("A" + f + "E", "A" + f + "S");
        g.connect("A" + f + "S", "A" + f + "W");

        g.connect("B" + f + "W", "B" + f + "N");
        g.connect("B" + f + "N", "B" + f + "E");
        g.connect("B" + f + "E", "B" + f + "S");
        g.connect("B" + f + "S", "B" + f + "W");

        g.connect("C" + f + "W", "C" + f + "N");
        g.connect("C" + f + "N", "C" + f + "E");
        g.connect("C" + f + "E", "C" + f + "S");
        g.connect("C" + f + "S", "C" + f + "W");

        // Cross-section corridors within this floor
        g.connect("A" + f + "E", "B" + f + "W");
        g.connect("B" + f + "E", "C" + f + "W");
    }
}