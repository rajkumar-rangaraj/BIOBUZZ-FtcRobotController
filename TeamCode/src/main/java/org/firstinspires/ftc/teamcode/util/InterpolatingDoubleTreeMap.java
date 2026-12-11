package org.firstinspires.ftc.teamcode.util;

import java.util.TreeMap;

public class InterpolatingDoubleTreeMap {
    private final TreeMap<Double, Double> map;

    public InterpolatingDoubleTreeMap() {
        map = new TreeMap<>();
    }

    public void put(Double key, Double value) {
        if (key == null || value == null) {
            return;
        }
        map.put(key, value);
    }

    public Double get(Double key) {
        Double value = map.get(key);

        if (value == null) {
            Double ceilingKey = map.ceilingKey(key);
            Double floorKey = map.floorKey(key);

            if (ceilingKey == null && floorKey == null) {
                return null;
            }
            if (ceilingKey == null) {
                return map.get(floorKey);
            }
            if (floorKey == null) {
                return map.get(ceilingKey);
            }

            Double floor = map.get(floorKey);
            Double ceiling = map.get(ceilingKey);

            if (floor == null || ceiling == null) {
                return null;
            }

            double t = (key - floorKey) / (ceilingKey - floorKey);
            return floor + t * (ceiling - floor);
        } else {
            return value;
        }
    }
}
