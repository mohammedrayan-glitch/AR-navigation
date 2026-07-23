package com.vslam.orbslam3.vslamactivity.navigation;

/**
 * Floor 2 -- mirrors Floor 3's A -> B -> C layout (symmetry), different rooms:
 *   A2N = A220, A2S = A201-219 + elevator, B2N = B220/B221, C2N = C220/C221.
 * Coordinates/topology copied from Floor3Graph.
 */
public class Floor2Graph {
    public static NavGraph build() {
        NavGraph g = new NavGraph();

        // ===== Section A =====
        g.addNode(new NavNode("A2W", "A Entrance (glass wall)",     -4, 0,  "entrance"));
        g.addNode(new NavNode("A2N", "A220",                         0, 4,  "room"));
        g.addNode(new NavNode("A2S", "A201-219 + Elevator",          0, -4, "room"));
        g.addNode(new NavNode("A2E", "A->B Transition + Stairs",     4, 0,  "junction"));

        // ===== Section B =====
        g.addNode(new NavNode("B2W", "B->A Transition",             36, 0,  "junction"));
        g.addNode(new NavNode("B2N", "B220 + B221",                 40, 4,  "room"));
        g.addNode(new NavNode("B2S", "B201-219 + Elevator",         40, -4, "room"));
        g.addNode(new NavNode("B2E", "B->C Transition + Stairs",    44, 0,  "junction"));

        // ===== Section C =====
        g.addNode(new NavNode("C2W", "C->B Transition",             76, 0,  "junction"));
        g.addNode(new NavNode("C2N", "C220 + C221",                 80, 4,  "room"));
        g.addNode(new NavNode("C2S", "C201-219 + Elevator",         80, -4, "room"));
        g.addNode(new NavNode("C2E", "C Entrance + Stairs",         84, 0,  "entrance"));

        // ===== Internal connections (square perimeter loop) per section =====
        g.connect("A2W", "A2N");
        g.connect("A2N", "A2E");
        g.connect("A2E", "A2S");
        g.connect("A2S", "A2W");

        g.connect("B2W", "B2N");
        g.connect("B2N", "B2E");
        g.connect("B2E", "B2S");
        g.connect("B2S", "B2W");

        g.connect("C2W", "C2N");
        g.connect("C2N", "C2E");
        g.connect("C2E", "C2S");
        g.connect("C2S", "C2W");

        // ===== Cross-section corridors =====
        g.connect("A2E", "B2W");
        g.connect("B2E", "C2W");

        return g;
    }
}
