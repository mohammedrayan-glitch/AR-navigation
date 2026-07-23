package com.vslam.orbslam3.vslamactivity.navigation;

public class Floor3Graph {
    public static NavGraph build() {
        NavGraph g = new NavGraph();

        // ===== Section A =====
        g.addNode(new NavNode("A3W", "A Entrance",                 -4, 0,  "entrance"));
        g.addNode(new NavNode("A3N", "A300 Auditorium",             0, 4,  "room"));
        g.addNode(new NavNode("A3S", "A301-319 + Elevator",         0, -4, "room"));
        g.addNode(new NavNode("A3E", "A->B Transition + Stairs",    4, 0,  "junction"));

        // ===== Section B =====
        g.addNode(new NavNode("B3W", "B->A Transition",            36, 0,  "junction"));
        g.addNode(new NavNode("B3N", "Cafeteria (Fabiola / Bites&Beats)", 40, 4, "room"));
        g.addNode(new NavNode("B3S", "B301-319 + Elevator",         40, -4, "room"));
        g.addNode(new NavNode("B3E", "B->C Transition + Stairs",    44, 0,  "junction"));

        // ===== Section C =====
        g.addNode(new NavNode("C3W", "C->B Transition",            76, 0,  "junction"));
        g.addNode(new NavNode("C3N", "C320 + C321",                 80, 4,  "room"));
        g.addNode(new NavNode("C3S", "C301-319 + Elevator",         80, -4, "room"));
        g.addNode(new NavNode("C3E", "C Entrance + Stairs",         84, 0,  "entrance"));

        // ===== Internal connections (square perimeter loop) per section =====
        // Section A
        g.connect("A3W", "A3N");
        g.connect("A3N", "A3E");
        g.connect("A3E", "A3S");
        g.connect("A3S", "A3W");

        // Section B
        g.connect("B3W", "B3N");
        g.connect("B3N", "B3E");
        g.connect("B3E", "B3S");
        g.connect("B3S", "B3W");

        // Section C
        g.connect("C3W", "C3N");
        g.connect("C3N", "C3E");
        g.connect("C3E", "C3S");
        g.connect("C3S", "C3W");

        // ===== Cross-section corridors (~32m each) =====
        g.connect("A3E", "B3W");
        g.connect("B3E", "C3W");

        return g;
    }
}