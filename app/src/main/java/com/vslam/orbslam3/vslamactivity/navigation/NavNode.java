package com.vslam.orbslam3.vslamactivity.navigation;

public class NavNode {
    public String id;
    public String label;
    public double x, y;
    public String type;

    public NavNode(String id, String label, double x, double y, String type) {
        this.id = id;
        this.label = label;
        this.x = x;
        this.y = y;
        this.type = type;
    }
}