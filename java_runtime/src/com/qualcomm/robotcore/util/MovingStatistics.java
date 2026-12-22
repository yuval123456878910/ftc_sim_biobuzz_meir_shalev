package com.qualcomm.robotcore.util;

import java.util.ArrayDeque;

public class MovingStatistics {
    private final int capacity;
    private final ArrayDeque<Double> v = new ArrayDeque<>();
    public MovingStatistics(int capacity) { this.capacity = capacity; }
    public int getCount() { return v.size(); }
    public void add(double x) { if (v.size() >= capacity) v.removeFirst(); v.addLast(x); }
    public void clear() { v.clear(); }
    public double getMean() { double s = 0; for (double x : v) s += x; return v.isEmpty() ? 0 : s / v.size(); }
    public double getVariance() {
        if (v.size() < 2) return 0;
        double m = getMean(), s = 0;
        for (double x : v) s += (x - m) * (x - m);
        return s / (v.size() - 1);
    }
    public double getStandardDeviation() { return Math.sqrt(getVariance()); }
}
